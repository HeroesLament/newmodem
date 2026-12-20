//! Builds, flashes and watches the newmodem firmware on an ESP32-S3:
//! `cargo xtask help`.

use std::env;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::thread;
use std::time::{Duration, Instant};

const USAGE: &str = "usage: cargo xtask COMMAND [--port PORT] [--sim FILE] [CELL]
  build    builds the firmware, with the SIM card in it if there is one
  flash    builds it and writes it, with its boot loader, to the board
  monitor  shows what the board says (Ctrl-C to stop)
  run      flash, then monitor
  ports    lists the boards that are plugged in
  doctor   checks that the tools are there
The SIM card is a file holding the identity (IMSI), the key and the OPc,
separated by spaces, key and OPc in hex: --sim FILE, else NEWMODEM_SIM if set
(the same three, not a file name), else newmodem.sim in the repository, which
git ignores. Without one the firmware waits for one over USB (newmodem board).
The port is found by itself when one board is plugged in.
CELL is where the firmware looks for the cell, and whom it pings once online:
  --arfcn N --ssb-arfcn N   as the gNB's log gives them (dl_arfcn, dl_ssb_arfcn)
  --centre-hz HZ --ssb-offset SUBCARRIERS
  --to ADDRESS              (default 10.45.0.1)
The default cell is at 2489 MHz, its block 10 subcarriers below the centre.
--bin banks flashes the probe of the sample engine instead of the phone.
Flashing uses espflash (cargo install espflash), else esptool.";

/// Where the firmware is built, from the root of the repository.
const FIRMWARE: &str = "firmware";
const RELEASE: &str = "firmware/target/xtensa-esp32s3-none-elf/release";
const BOOTLOADER: &str = "firmware/esp32s3-bootloader.bin";
const PARTITIONS: &str = "firmware/partitions.bin";

/// What went wrong, for the person at the keyboard.
type Result<T> = std::result::Result<T, String>;

#[derive(Default)]
struct Options {
    port: Option<String>,
    sim: Option<PathBuf>,
    /// Which program of the firmware crate: `newmodem`, or `banks`, which
    /// finds out what the sample engine can do.
    bin: Option<String>,
    /// Settings built into the firmware, as variables of its build.
    build: Vec<(&'static str, String)>,
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let Some((command, rest)) = args.split_first() else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    let options = match parse(rest) {
        Ok(options) => options,
        Err(e) => {
            eprintln!("xtask: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let done = match command.as_str() {
        "build" => build(&options).map(|_| ()),
        "flash" => build(&options).and_then(|()| flash(&options).map(|_| ())),
        "monitor" => port(&options).and_then(|port| monitor(&port)),
        "run" => run(&options),
        "ports" => ports(),
        "doctor" => doctor(),
        "help" | "--help" | "-h" => {
            println!("{USAGE}");
            Ok(())
        }
        other => Err(format!("no command {other}\n\n{USAGE}")),
    };
    match done {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("xtask: {e}");
            ExitCode::FAILURE
        }
    }
}

fn parse(args: &[String]) -> Result<Options> {
    let mut options = Options::default();
    let (mut arfcn, mut ssb_arfcn) = (None, None);
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        let mut value = || args.next().cloned().ok_or(format!("{arg} needs a value"));
        let number = |v: String| v.parse::<u32>().map_err(|_| format!("{arg}: {v} is no channel number"));
        match arg.as_str() {
            "--port" | "-p" => options.port = Some(value()?),
            "--sim" | "-s" => options.sim = Some(PathBuf::from(value()?)),
            "--bin" => options.bin = Some(value()?),
            "--arfcn" => arfcn = Some(number(value()?)?),
            "--ssb-arfcn" => ssb_arfcn = Some(number(value()?)?),
            "--centre-hz" => options.build.push(("NEWMODEM_CENTRE_HZ", value()?)),
            "--ssb-offset" => options.build.push(("NEWMODEM_SSB_OFFSET", value()?)),
            "--to" => options.build.push(("NEWMODEM_PING", value()?)),
            other => return Err(format!("unknown option {other}")),
        }
    }
    match (arfcn, ssb_arfcn) {
        (Some(centre), Some(ssb)) => {
            let hz = nrwave::phy::arfcn::hz(centre).ok_or("--arfcn: no such channel")?;
            let offset = nrwave::phy::arfcn::ssb_offset(centre, ssb)
                .ok_or("--ssb-arfcn: not a whole number of 15 kHz subcarriers from --arfcn")?;
            options.build.push(("NEWMODEM_CENTRE_HZ", hz.to_string()));
            options.build.push(("NEWMODEM_SSB_OFFSET", offset.to_string()));
        }
        (None, None) => {}
        _ => return Err("--arfcn and --ssb-arfcn go together".into()),
    }
    Ok(options)
}

/// The root of the repository.
fn root() -> PathBuf {
    let xtask = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    xtask.parent().map_or(xtask.clone(), Path::to_path_buf)
}

fn run(options: &Options) -> Result<()> {
    build(options)?;
    let port = flash(options)?;
    // The board restarts, and its USB port goes away for a moment.
    thread::sleep(Duration::from_millis(500));
    let started = Instant::now();
    while !Path::new(&port).exists() {
        if started.elapsed() > Duration::from_secs(10) {
            return Err(format!("{port} did not come back after flashing"));
        }
        thread::sleep(Duration::from_millis(100));
    }
    monitor(&port)
}

/// The SIM card, as the firmware takes it: identity, key and OPc separated
/// by spaces. `None` if there is none. Never printed.
fn sim(options: &Options) -> Result<Option<String>> {
    let (text, from) = if let Some(file) = &options.sim {
        let text = fs::read_to_string(file).map_err(|e| format!("cannot read {}: {e}", file.display()))?;
        (text, file.display().to_string())
    } else if let Ok(text) = env::var("NEWMODEM_SIM") {
        (text, "NEWMODEM_SIM".into())
    } else {
        let file = root().join("newmodem.sim");
        match fs::read_to_string(&file) {
            Ok(text) => (text, file.display().to_string()),
            Err(_) => return Ok(None),
        }
    };
    let parts: Vec<&str> = text.split_whitespace().collect();
    let hex = |s: &str| s.len() == 32 && s.bytes().all(|b| b.is_ascii_hexdigit());
    match parts[..] {
        [imsi, key, opc] if (6..=15).contains(&imsi.len()) && imsi.bytes().all(|b| b.is_ascii_digit()) => {
            if !hex(key) || !hex(opc) {
                return Err(format!("{from}: the key and the OPc are 32 hex digits each"));
            }
            Ok(Some(parts.join(" ")))
        }
        _ => Err(format!("{from}: expected the identity (IMSI), the key and the OPc, separated by spaces")),
    }
}

/// The variables that Espressif's `export-esp.sh` sets, which put its
/// compiler on the path.
fn esp_environment() -> Vec<(String, String)> {
    let Some(home) = env::var_os("HOME") else { return Vec::new() };
    let Ok(text) = fs::read_to_string(Path::new(&home).join("export-esp.sh")) else { return Vec::new() };
    let path = env::var("PATH").unwrap_or_default();
    text.lines()
        .filter_map(|line| line.trim().strip_prefix("export "))
        .filter_map(|assignment| assignment.split_once('='))
        .map(|(name, value)| {
            let value = value.trim_matches('"').replace("$PATH", &path).replace("${PATH}", &path);
            (name.to_string(), value)
        })
        .collect()
}

/// A command for the firmware's own toolchain. What cargo set for this
/// program would pick the toolchain of the host instead.
fn for_firmware(program: &str) -> Command {
    let mut command = Command::new(program);
    for (name, _) in env::vars() {
        let inherited = name.starts_with("CARGO_") && name != "CARGO_HOME";
        if inherited || ["RUSTUP_TOOLCHAIN", "RUSTC", "RUSTDOC", "CARGO", "RUSTFLAGS"].contains(&name.as_str()) {
            command.env_remove(name);
        }
    }
    command.envs(esp_environment());
    command
}

fn build(options: &Options) -> Result<()> {
    let sim = sim(options)?;
    let mut cargo = for_firmware("cargo");
    cargo.current_dir(root().join(FIRMWARE)).args(["build", "--release"]);
    // What is not given is the firmware's default, not what an earlier
    // build was given.
    for name in ["NEWMODEM_CENTRE_HZ", "NEWMODEM_SSB_OFFSET", "NEWMODEM_PING"] {
        match options.build.iter().rev().find(|(n, _)| *n == name) {
            Some((_, value)) => {
                println!("{name}={value}");
                cargo.env(name, value);
            }
            None => {
                cargo.env_remove(name);
            }
        }
    }
    match &sim {
        Some(sim) => {
            println!("building the firmware with the SIM card in it");
            cargo.env("NEWMODEM_SIM", sim);
        }
        None => {
            println!("building the firmware without a SIM card: it will wait for one over USB (newmodem board)");
            cargo.env_remove("NEWMODEM_SIM");
        }
    }
    status(&mut cargo, "cargo build of the firmware")
}

/// Writes the firmware to the board. Returns the port.
fn flash(options: &Options) -> Result<String> {
    let port = port(options)?;
    let root = root();
    let bin = options.bin.as_deref().unwrap_or("newmodem");
    let elf = root.join(RELEASE).join(bin);
    let bin_image = format!("firmware/target/{bin}.bin");
    if found("espflash") {
        let mut espflash = Command::new("espflash");
        espflash.current_dir(&root).args(["flash", "--chip", "esp32s3", "--port", &port]);
        espflash.args(["--bootloader", BOOTLOADER, "--partition-table", PARTITIONS]);
        espflash.args(["--flash-mode", "dio", "--flash-freq", "80mhz", "--flash-size", "16mb"]);
        espflash.arg(&elf);
        status(&mut espflash, "espflash")?;
    } else if found("esptool") {
        let flash = ["--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "16MB"];
        let mut image = Command::new("esptool");
        image.current_dir(&root).args(["--chip", "esp32s3", "elf2image"]).args(flash);
        image.arg("--output").arg(&bin_image).arg(&elf);
        status(&mut image, "esptool elf2image")?;
        let mut write = Command::new("esptool");
        write.current_dir(&root).args(["--chip", "esp32s3", "--port", &port, "--after", "watchdog-reset"]);
        write.arg("write-flash").args(flash);
        write.args(["0", BOOTLOADER, "0x8000", PARTITIONS, "0x10000", &bin_image]);
        status(&mut write, "esptool write-flash")?;
    } else {
        return Err("neither espflash nor esptool is installed: cargo install espflash".into());
    }
    Ok(port)
}

/// Shows what the board says until Ctrl-C.
fn monitor(port: &str) -> Result<()> {
    let mut board =
        File::options().read(true).write(true).open(port).map_err(|e| format!("cannot open {port}: {e}"))?;
    raw(port)?;
    println!("--- {port}, Ctrl-C to stop ---");
    let mut out = io::stdout().lock();
    let mut buffer = [0; 512];
    let mut asked = false;
    loop {
        let n = board.read(&mut buffer).map_err(|e| format!("{port}: {e}"))?;
        if n == 0 {
            return Err(format!("{port} went away"));
        }
        let text = &buffer[..n];
        // The firmware without a SIM card asks for one with this byte.
        if !asked && text.contains(&0xff) {
            asked = true;
            eprintln!("\n--- the board asks for a SIM card: build with one, or use newmodem board ---");
        }
        let text: Vec<u8> = text.iter().copied().filter(|&b| b != b'\r' && b != 0xff).collect();
        out.write_all(&text).and_then(|()| out.flush()).map_err(|e| e.to_string())?;
    }
}

/// No echo and no line editing on the port, for as long as it is open.
fn raw(port: &str) -> Result<()> {
    let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
    status(Command::new("stty").args([flag, port, "raw", "-echo"]), "stty")
}

/// The board's port: the one asked for, or the only one plugged in.
fn port(options: &Options) -> Result<String> {
    if let Some(port) = &options.port {
        return Ok(port.clone());
    }
    match &candidates()[..] {
        [one] => Ok(one.clone()),
        [] => Err("no board found; plug one in, or give --port".into()),
        many => Err(format!("more than one port, choose with --port: {}", many.join(" "))),
    }
}

/// The USB serial ports, where an ESP32-S3's own USB shows up.
fn candidates() -> Vec<String> {
    let prefixes: &[&str] = if cfg!(target_os = "macos") { &["cu.usbmodem"] } else { &["ttyACM", "ttyUSB"] };
    let mut ports: Vec<String> = fs::read_dir("/dev")
        .map(|entries| {
            entries
                .filter_map(|e| e.ok()?.file_name().into_string().ok())
                .filter(|name| prefixes.iter().any(|p| name.starts_with(p)))
                .map(|name| format!("/dev/{name}"))
                .collect()
        })
        .unwrap_or_default();
    ports.sort();
    ports
}

fn ports() -> Result<()> {
    let ports = candidates();
    if ports.is_empty() {
        println!("no board found");
    }
    ports.iter().for_each(|p| println!("{p}"));
    Ok(())
}

fn doctor() -> Result<()> {
    let firmware_cargo = for_firmware("cargo")
        .current_dir(root().join(FIRMWARE))
        .args(["--version"])
        .output()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string());
    let checks = [
        ("the esp Rust toolchain (espup install)", matches!(&firmware_cargo, Ok(v) if !v.is_empty())),
        ("xtensa-esp-elf-gcc, from ~/export-esp.sh", found_with("xtensa-esp-elf-gcc", &esp_environment())),
        ("espflash or esptool", found("espflash") || found("esptool")),
        ("a SIM card (--sim, NEWMODEM_SIM or newmodem.sim)", sim(&Options::default()).ok().flatten().is_some()),
        ("a board plugged in", !candidates().is_empty()),
    ];
    for (what, ok) in checks {
        println!("{} {what}", if ok { "ok     " } else { "missing" });
    }
    Ok(())
}

fn found(program: &str) -> bool {
    found_with(program, &[])
}

/// True if `program` is on the path, with `environment` applied.
fn found_with(program: &str, environment: &[(String, String)]) -> bool {
    let path = environment.iter().find(|(n, _)| n == "PATH").map(|(_, v)| v.clone());
    let path = path.or_else(|| env::var("PATH").ok()).unwrap_or_default();
    env::split_paths(&path).any(|dir| dir.join(program).is_file())
}

fn status(command: &mut Command, what: &str) -> Result<()> {
    match command.status() {
        Ok(s) if s.success() => Ok(()),
        Ok(s) => Err(format!("{what} failed ({s})")),
        Err(e) => Err(format!("cannot run {what}: {e}")),
    }
}
