//! Runs the phone on a PC: against a base station over a simulated radio, or
//! by its own radio on an ESP32-S3 board.

use std::net::Ipv4Addr;
use std::process::ExitCode;
use std::time::Instant;

use nrwave::phy::search::{Cell, Search};
use nrwave::phy::{EARLY, FRAME, SLOT};
use nrwave::radio::{Radio, Sample, SampleTime, MAX_BURST};
use nrwave::remote;
use nrwave::zmq::Error;

#[path = "shared/mod.rs"]
mod shared;
use shared::{connect, finish, read_sim, sib1, Then};

const USAGE: &str = "usage: newmodem scan BASE_STATION:PORT LISTEN:PORT SSB_OFFSET [COUNT]
       newmodem record BASE_STATION:PORT LISTEN:PORT SSB_OFFSET FILE
       newmodem capture BASE_STATION:PORT LISTEN:PORT SSB_OFFSET MILLISECONDS FILE
       newmodem sib1 BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ [FILE]
       newmodem connect BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ
       newmodem ping BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ SIM ADDRESS
       newmodem board SERIAL_PORT SIM ADDRESS
  scan    finds the cell whose synchronisation block lies SSB_OFFSET
          subcarriers from the centre of the channel, COUNT times
  record  finds it once and saves the recording it was found in, as pairs of
          little-endian 16-bit integers
  capture finds it and saves the signal from the start of the next frame
  sib1    finds the cell on the channel centred on CENTRE_HZ and reads whose
          it is; saves the slot that told it
  connect does the same, then calls the cell and asks for a connection
  ping    does the same, registers with the network as the SIM card in the file
          SIM (identity, key and OPc, separated by spaces) and pings ADDRESS
  board   has the newmodem on a board at SERIAL_PORT register as SIM by its own
          radio and ping ADDRESS, and shows what it says
The simulated radio is the ZeroMQ one of OCUDU and srsRAN. It runs at
7.68 MS/s, or at NEWMODEM_ZMQ_HZ if that is set to the base station's rate.
Tools for testing, such as handover between two base stations, are in
newmodem-lab.";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let usage = || {
        eprintln!("{USAGE}");
        ExitCode::from(2)
    };
    match args[..] {
        [command @ ("sib1" | "connect"), station, listen, offset, centre, ref file @ ..] if file.len() < 2 => {
            let (Ok(offset), Ok(centre_hz)) = (offset.parse(), centre.parse()) else { return usage() };
            let then = if command == "connect" { Then::Connect } else { Then::Stop };
            finish(
                connect(station, listen).and_then(|radio| sib1(radio, offset, centre_hz, file.first().copied(), then)),
            )
        }
        ["ping", station, listen, offset, centre, card, address] => {
            let (Ok(offset), Ok(centre_hz), Ok(address)) =
                (offset.parse(), centre.parse(), address.parse::<Ipv4Addr>())
            else {
                return usage();
            };
            let Some(sim) = std::fs::read_to_string(card).ok().and_then(|s| read_sim(&s)) else {
                eprintln!("newmodem: no SIM card in {card}");
                return ExitCode::from(2);
            };
            let then = Then::Ping(sim, address.octets());
            finish(connect(station, listen).and_then(|radio| sib1(radio, offset, centre_hz, None, then)))
        }
        ["board", port, card, address] => {
            let sim = std::fs::read_to_string(card).ok().and_then(|s| read_sim(&s));
            let (Some(sim), Ok(address)) = (sim, address.parse::<Ipv4Addr>()) else {
                eprintln!("newmodem: no SIM card in {card}, or {address} is no address");
                return ExitCode::from(2);
            };
            let card = remote::card(&sim, address.octets());
            finish(shared::on_air(port, &card, None).map(|()| true).map_err(Error::from))
        }
        ["capture", station, listen, offset, length, file] => {
            let (Ok(offset), Ok(length)) = (offset.parse(), length.parse()) else { return usage() };
            finish(capture(station, listen, offset, length, file))
        }
        ["scan", station, listen, offset, ref count @ ..] if count.len() < 2 => {
            let count = count.first().map_or(Ok(1), |c| c.parse());
            let (Ok(offset), Ok(count)) = (offset.parse(), count) else { return usage() };
            finish(scan(station, listen, offset, count, None))
        }
        ["record", station, listen, offset, file] => {
            let Ok(offset) = offset.parse() else { return usage() };
            finish(scan(station, listen, offset, 1, Some(file)))
        }
        _ => usage(),
    }
}

fn capture(station: &str, listen: &str, offset: i16, length: usize, file: &str) -> Result<bool, Error> {
    let mut radio = connect(station, listen)?;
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

fn scan(station: &str, listen: &str, offset: i16, count: u32, file: Option<&str>) -> Result<bool, Error> {
    let mut radio = connect(station, listen)?;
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
