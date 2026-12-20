//! Runs the phone on a PC: against a base station over a simulated radio, or
//! by its own radio on an ESP32-S3 board.

use std::net::Ipv4Addr;
use std::process::ExitCode;
use std::time::Instant;

use nrwave::phy::arfcn;
use nrwave::phy::search::{Cell, Search};
use nrwave::phy::{EARLY, FRAME, SLOT};
use nrwave::radio::{Radio, Sample, SampleTime, MAX_BURST};
use nrwave::remote;
use nrwave::stack::nas::Sim;
use nrwave::zmq::{Error, SimulatedRadio};

#[path = "shared/mod.rs"]
mod shared;
use shared::{connect, finish, read_sim, sib1, Then};

const USAGE: &str = "usage: newmodem COMMAND [OPTIONS]
  ping     registers with the network and pings
  connect  calls the cell and asks for a connection, without registering
  sib1     finds the cell and reads whose it is
  scan     finds the cell, --count times
  record   finds the cell and saves the recording it was found in (--out)
  capture  finds the cell and saves --ms milliseconds from the next frame (--out)
  board    has the newmodem on an ESP32-S3 board register by its own radio and
           ping, and shows what it says

Where the cell is (all but board):
  --arfcn N --ssb-arfcn N   the channel and its synchronisation block, as the
                            gNB's log gives them (dl_arfcn, dl_ssb_arfcn)
  --centre-hz HZ --ssb-offset SUBCARRIERS
                            the same, as a frequency and the block's place
  --gnb HOST:PORT           the gNB's ZeroMQ radio (default localhost:4556)
  --listen ADDRESS:PORT     where the gNB fetches what the phone sends
                            (default 0.0.0.0:4557)
  --zmq-hz HZ               the gNB's sample rate; found by itself if not given

Who the phone is and what it does (ping, board):
  --sim FILE   identity (IMSI), key and OPc, separated by spaces (default
               newmodem.sim)
  --to ADDRESS whom to ping (default 10.45.0.1, the network's end in Open5GS)
  --port PORT  the board's serial port (board; found by itself if only one)

Other: --count N (scan), --out FILE (record, capture, sib1), --ms N (capture).
Test setups with two cells, interference and LibreSDR boards are in lab/.";

/// What the command line says, by name.
struct Options {
    pairs: Vec<(String, String)>,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut pairs = Vec::new();
        let mut args = args.iter();
        while let Some(name) = args.next() {
            let Some(name) = name.strip_prefix("--") else { return Err(format!("unexpected {name}")) };
            let value = args.next().ok_or(format!("--{name} needs a value"))?;
            pairs.push((name.to_string(), value.clone()));
        }
        Ok(Self { pairs })
    }

    fn text(&self, name: &str) -> Option<&str> {
        self.pairs.iter().rev().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    fn number<T: std::str::FromStr>(&self, name: &str) -> Result<Option<T>, String> {
        self.text(name).map(|v| v.parse().map_err(|_| format!("--{name}: {v} is no number"))).transpose()
    }

    /// Names that no command knows.
    fn unknown(&self, known: &[&str]) -> Option<&str> {
        self.pairs.iter().map(|(n, _)| n.as_str()).find(|n| !known.contains(n))
    }

    /// The centre of the channel and where its synchronisation block lies.
    fn cell(&self) -> Result<(u32, i16), String> {
        match (self.number::<u32>("arfcn")?, self.number::<u32>("ssb-arfcn")?) {
            (Some(centre), Some(ssb)) => {
                let hz = arfcn::hz(centre).ok_or("--arfcn: no such channel")?;
                let offset = arfcn::ssb_offset(centre, ssb)
                    .ok_or("--ssb-arfcn: not a whole number of 15 kHz subcarriers from --arfcn")?;
                Ok((u32::try_from(hz).map_err(|_| "--arfcn: above 4.29 GHz")?, offset))
            }
            (None, None) => match (self.number("centre-hz")?, self.number("ssb-offset")?) {
                (Some(hz), Some(offset)) => Ok((hz, offset)),
                _ => Err("where is the cell? --arfcn and --ssb-arfcn, or --centre-hz and --ssb-offset".into()),
            },
            _ => Err("--arfcn and --ssb-arfcn go together".into()),
        }
    }

    fn gnb(&self) -> (&str, &str) {
        (self.text("gnb").unwrap_or("localhost:4556"), self.text("listen").unwrap_or("0.0.0.0:4557"))
    }

    fn sim(&self) -> Result<Sim, String> {
        let file = self.text("sim").unwrap_or("newmodem.sim");
        let text = std::fs::read_to_string(file).map_err(|e| format!("no SIM card in {file}: {e}"))?;
        read_sim(&text).ok_or(format!("{file}: expected the identity (IMSI), the key and the OPc"))
    }

    fn to(&self) -> Result<[u8; 4], String> {
        let to = self.text("to").unwrap_or("10.45.0.1");
        to.parse::<Ipv4Addr>().map(|a| a.octets()).map_err(|_| format!("--to: {to} is no IPv4 address"))
    }
}

const WHERE: &[&str] = &["arfcn", "ssb-arfcn", "centre-hz", "ssb-offset", "gnb", "listen", "zmq-hz"];

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some((command, rest)) = args.split_first() else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    if matches!(command.as_str(), "help" | "--help" | "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    match Options::parse(rest).and_then(|options| run(command, &options)) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("newmodem: {e}\n(newmodem help lists the options)");
            ExitCode::from(2)
        }
    }
}

fn run(command: &str, options: &Options) -> Result<ExitCode, String> {
    let extra: &[&str] = match command {
        "ping" => &["sim", "to"],
        "sib1" => &["out"],
        "scan" => &["count"],
        "record" => &["out"],
        "capture" => &["out", "ms"],
        "board" => &["sim", "to", "port"],
        "connect" => &[],
        other => return Err(format!("no command {other}")),
    };
    let known: Vec<&str> = if command == "board" { extra.to_vec() } else { [WHERE, extra].concat() };
    if let Some(name) = options.unknown(&known) {
        return Err(format!("{command} takes no --{name}"));
    }
    if command == "board" {
        let card = remote::card(&options.sim()?, options.to()?);
        let port = match options.text("port") {
            Some(port) => port.to_string(),
            None => shared::board_port()?,
        };
        return Ok(finish(shared::on_air(&port, &card, None).map(|()| true).map_err(Error::from)));
    }
    let (centre_hz, offset) = options.cell()?;
    let (station, listen) = options.gnb();
    let hz = options.number("zmq-hz")?;
    let out = options.text("out");
    let radio = || connect(station, listen, hz);
    let done = match command {
        "ping" => {
            let then = Then::Ping(options.sim()?, options.to()?);
            radio().and_then(|radio| sib1(radio, offset, centre_hz, None, then))
        }
        "connect" => radio().and_then(|radio| sib1(radio, offset, centre_hz, None, Then::Connect)),
        "sib1" => radio().and_then(|radio| sib1(radio, offset, centre_hz, out, Then::Stop)),
        "scan" => {
            let count = options.number("count")?.unwrap_or(1);
            radio().and_then(|radio| scan(radio, offset, count, None))
        }
        "record" => {
            let out = out.ok_or("record needs --out FILE")?;
            radio().and_then(|radio| scan(radio, offset, 1, Some(out)))
        }
        "capture" => {
            let ms = options.number("ms")?.ok_or("capture needs --ms N")?;
            let out = out.ok_or("capture needs --out FILE")?;
            radio().and_then(|radio| capture(radio, offset, ms, out))
        }
        _ => unreachable!("checked above"),
    };
    Ok(finish(done))
}

fn capture(mut radio: SimulatedRadio, offset: i16, length: usize, file: &str) -> Result<bool, Error> {
    let mut burst = vec![Sample::ZERO; MAX_BURST];
    let mut search = Box::new(Search::new(offset));
    let Some((at, cell)) = search.run(&mut radio, &mut burst, 6)? else {
        return Ok(false);
    };
    let start = (at.0 as i64 + cell.frame_start as i64 + FRAME as i64) as u64 - EARLY as u64;
    let mut bytes = Vec::with_capacity(4 * SLOT * length);
    for i in 0..length {
        let slot = &mut burst[..SLOT];
        radio.receive(SampleTime(start) + (i * SLOT) as u64, slot)?;
        bytes.extend(slot.iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes));
    }
    std::fs::write(file, bytes)?;
    println!("cell {}, {length} ms from frame {}, {cell:?}", cell.pci.get(), (cell.broadcast.frame + 1) % 1024);
    Ok(true)
}

fn scan(mut radio: SimulatedRadio, offset: i16, count: u32, file: Option<&str>) -> Result<bool, Error> {
    let mut search = Box::new(Search::new(offset));
    let mut burst = vec![Sample::ZERO; MAX_BURST];
    let mut first: Option<(SampleTime, Cell)> = None;
    for _ in 0..count {
        let Some((at, cell)) = search.run(&mut radio, &mut burst, 6)? else {
            return Ok(false);
        };
        if let Some(file) = file {
            let bytes: Vec<u8> = burst.iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes).collect();
            std::fs::write(file, bytes)?;
        }
        let started = Instant::now();
        search.in_recording(&burst);
        let took = started.elapsed();
        println!("cell {} frame {} {:?}", cell.pci.get(), cell.broadcast.frame, cell.broadcast.mib);
        println!(
            "  frame starts at sample {}, {} Hz off, quality {}, {took:?} of computing",
            at.0 as i64 + cell.frame_start as i64,
            cell.frequency_offset_hz,
            cell.quality,
        );
        if let Some((t, was)) = first {
            // Frame numbers and sample counts have to tell the same time.
            let samples = (at.0 as i64 + cell.frame_start as i64) - (t.0 as i64 + was.frame_start as i64);
            let frames = (cell.broadcast.frame as i64 - was.broadcast.frame as i64).rem_euclid(1024);
            let drift = samples - frames * 10 * SLOT as i64;
            println!("  {frames} frames after the first, {} samples adrift", drift % (1024 * 10 * SLOT as i64));
        } else {
            first = Some((at, cell));
        }
        // Somewhere else in the next frames.
        let pause = radio.now() + 3 * SLOT as u64;
        radio.receive(pause, &mut burst[..1])?;
    }
    Ok(true)
}
