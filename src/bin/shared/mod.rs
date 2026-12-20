//! What the command line tools have in common: the simulated radio, the SIM
//! card file, and the phone run against a cell.

#![allow(dead_code)]

use std::fs::File;
use std::io::{self, Read, Write};
use std::process::{Command, ExitCode};
use std::time::{SystemTime, UNIX_EPOCH};

use nrwave::phone::{self, Carrier, Memory, Phone};
use nrwave::phy::SLOT;
use nrwave::radio::{Radio, SampleTime};
use nrwave::remote;
use nrwave::stack::nas::Sim;
use nrwave::ue::trial::{self, News};
use nrwave::zmq::{Error, SimulatedRadio};

/// Called once when the board is online, with its address and the number of
/// its cell.
pub type Moving = Box<dyn FnOnce(u16, u16) + Send>;

pub fn finish(result: Result<bool, Error>) -> ExitCode {
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => {
            println!("nothing found");
            ExitCode::FAILURE
        }
        Err(e) => {
            eprintln!("newmodem: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Tells why the phone did not go on. Only a broken radio is an error.
pub fn failed(why: phone::Error<Error>) -> Result<bool, Error> {
    match why {
        phone::Error::Radio(e) => Err(e),
        why => {
            println!("{why}");
            Ok(false)
        }
    }
}

/// The simulated radio, at the base station's rate: `hz` if given, else
/// worked out from what the base station sends, else 7.68 MS/s.
pub fn connect(station: &str, listen: &str, hz: Option<u32>) -> Result<SimulatedRadio, Error> {
    let mut radio = SimulatedRadio::connect(station, listen)?;
    let Some(hz) = hz.map_or_else(|| radio.sense_rate(), |hz| Ok(Some(hz)))? else {
        eprintln!("newmodem: cannot tell the base station's rate; taking 7.68 MS/s (--zmq-hz sets it)");
        return Ok(radio);
    };
    // Searching is done in the narrow channel; the phone widens it when the
    // cell says it is wider.
    let mut radio = radio.at_rate(hz);
    let narrow = nrwave::phy::Waveform::NARROW.sample_rate_hz();
    if !radio.set_sample_rate_hz(narrow)? {
        return Err(Error::Protocol("the base station's rate is not 7.68 MS/s times a power of two"));
    }
    Ok(radio)
}

/// What to do with a cell whose SIB1 was read.
pub enum Then {
    Stop,
    Connect,
    Ping(Sim, [u8; 4]),
}

/// Reads a SIM card from its file.
pub fn read_sim(text: &str) -> Option<Sim> {
    let mut lines = text.split_whitespace();
    let identity = lines.next()?;
    let mut key = || Some(u128::from_str_radix(lines.next()?, 16).ok()?.to_be_bytes());
    Sim::new(identity, key()?, key()?)
}

pub fn sib1<R: Radio<Error = Error>>(
    radio: R,
    offset: i16,
    centre_hz: u32,
    file: Option<&str>,
    then: Then,
) -> Result<bool, Error> {
    let mut memory = Box::new(Memory::new());
    let mut phone = Phone::new(radio, &mut memory, Carrier { centre_hz, ssb_offset: offset });
    let ms = |from: SampleTime, to: SampleTime| (to - from) / SLOT as u64;
    let started = phone.radio().now();
    let mut camped = match phone.camp() {
        Ok(camped) => camped,
        Err(e) => return failed(e),
    };
    let now = camped.radio().now();
    let (cell, s) = (camped.cell(), camped.sib1());
    println!("cell {} frame {}, {} Hz off", cell.pci.get(), cell.broadcast.frame, cell.frequency_offset_hz);
    println!("SIB1 after {} ms", ms(started, now));
    println!("network {}, tracking area {:?}, cell {:#x} (gNB {})", s.plmn, s.tracking_area, s.cell, s.cell >> 14);
    if let Some(access) = &s.access {
        println!("{:?}, {} preambles, {:?}", access.occasions, access.preambles, access.turns);
    }
    if let Some(file) = file {
        let bytes: Vec<u8> = camped.recording().iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes).collect();
        std::fs::write(file, bytes)?;
    }
    let (sim, there) = match then {
        Then::Stop => return Ok(true),
        Then::Ping(sim, there) => (sim, Some(there)),
        // No network will know it, but the cell does not ask.
        Then::Connect => (Sim::new("001010000000001", [0; 16], [0; 16]).expect("15 digits"), None),
    };
    // Any number will do.
    let identity = SystemTime::now().duration_since(UNIX_EPOCH).map_or(1, |t| t.as_nanos() as u64) >> 4;
    let started = now;
    let mut connected = match camped.connect(sim, identity) {
        Ok(connected) => connected,
        Err(e) => return failed(e),
    };
    println!("connected after {} ms", ms(started, connected.radio().now()));
    let Some(there) = there else {
        // Let the last answer leave.
        return connected.linger(20).map(|()| true).or_else(failed);
    };
    let back = trial::run(&mut connected, there, 10_000, &mut |time, news| match news {
        News::Back(i, took) => println!("{time:5} ms  ping {i} came back after {took} ms"),
        News::Event(event) => println!("{time:5} ms  {event:?}"),
        News::Tick => {}
    });
    match back {
        Ok(back) => {
            println!("{back} of {} pings came back", trial::PINGS);
            Ok(back > 0)
        }
        Err(e) => failed(e),
    }
}

/// The settings last as long as the port is open.
pub fn set_up(port: &str) -> io::Result<()> {
    let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
    Command::new("stty").args([flag, port, "raw", "-echo"]).status().map(|_| ())
}

/// Has the board register with its own radio, and shows what it says until it
/// is done.
pub fn on_air(port: &str, card: &[u8], moving: Option<Moving>) -> io::Result<()> {
    let mut board = File::options().read(true).write(true).open(port)?;
    set_up(port)?;
    board.write_all(if moving.is_some() { b"UM" } else { b"UN" })?;
    let (mut byte, mut line) = ([0], Vec::new());
    let mut address = None;
    let mut cell: u16 = 1;
    let mut moving = moving;
    while line != b"END\r" {
        if byte == *b"\r" {
            let text = String::from_utf8_lossy(&line).into_owned();
            if let Some(hex) = text.trim().strip_prefix("CONNECTED as 0x") {
                address = u16::from_str_radix(hex, 16).ok();
            }
            if let Some(number) = text.trim().strip_prefix("cell ").and_then(|t| t.split(',').next()) {
                cell = number.parse().unwrap_or(1);
            }
            let online = address.filter(|_| text.contains("Online") && moving.is_some());
            if let (Some(address), Some(moving)) = (online, online.and_then(|_| moving.take())) {
                moving(address, cell);
            }
        }
        board.read_exact(&mut byte)?;
        if byte == [remote::MARK] {
            // It can only want the card.
            board.read_exact(&mut byte)?;
            board.write_all(card)?;
            continue;
        }
        if byte == *b"\n" {
            line.clear();
        } else {
            line.push(byte[0]);
        }
        io::stdout().write_all(&byte)?;
        io::stdout().flush()?;
    }
    Ok(())
}

/// The serial port of the only ESP32-S3 board plugged in.
pub fn board_port() -> Result<String, String> {
    let prefixes: &[&str] = if cfg!(target_os = "macos") { &["cu.usbmodem"] } else { &["ttyACM", "ttyUSB"] };
    let mut ports: Vec<String> = std::fs::read_dir("/dev")
        .map(|entries| {
            entries
                .filter_map(|e| e.ok()?.file_name().into_string().ok())
                .filter(|name| prefixes.iter().any(|p| name.starts_with(p)))
                .map(|name| format!("/dev/{name}"))
                .collect()
        })
        .unwrap_or_default();
    ports.sort();
    match &ports[..] {
        [one] => Ok(one.clone()),
        [] => Err("no board found; plug one in, or give --port".into()),
        many => Err(format!("more than one port, choose with --port: {}", many.join(" "))),
    }
}
