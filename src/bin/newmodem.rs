//! Runs the phone against a simulated base station.

use std::fs::File;
use std::io::{self, Read, Write};
use std::net::Ipv4Addr;
use std::process::{Command, ExitCode, Stdio};
use std::thread;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use nrwave::phone::{self, Carrier, Memory, Phone};
use nrwave::phy::search::{Cell, Search};
use nrwave::phy::{EARLY, FRAME, SLOT};
use nrwave::radio::{Radio, Sample, SampleTime, MAX_BURST};
use nrwave::remote::{self, Line};
use nrwave::stack::nas::Sim;
use nrwave::ue::trial::{self, News};
use nrwave::zmq::{Error, SimulatedRadio};

const USAGE: &str = "usage: newmodem scan BASE_STATION:PORT LISTEN:PORT SSB_OFFSET [COUNT]
       newmodem record BASE_STATION:PORT LISTEN:PORT SSB_OFFSET FILE
       newmodem capture BASE_STATION:PORT LISTEN:PORT SSB_OFFSET MILLISECONDS FILE
       newmodem sib1 BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ [FILE]
       newmodem connect BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ
       newmodem ping BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ SIM ADDRESS [STORM DECIBELS]
       newmodem lend BASE_STATION:PORT LISTEN:PORT
       newmodem board SERIAL_PORT SIM ADDRESS [COMMAND...]
  scan    finds the cell whose synchronisation block lies SSB_OFFSET
          subcarriers from the centre of the channel, COUNT times
  record  finds it once and saves the recording it was found in, as pairs of
          little-endian 16-bit integers
  capture finds it and saves the signal from the start of the next frame
  sib1    finds the cell on the channel centred on CENTRE_HZ and reads whose
          it is; saves the slot that told it
  connect does the same, then calls the cell and asks for a connection
  ping    does the same, registers with the network as the SIM card in the file
          SIM (identity, key and OPc) and pings ADDRESS; STORM is a recording at
          7.68 MS/s of what else is on the air, which is laid over the cell
          with its quiet moments DECIBELS below it
  lend    lets a newmodem elsewhere use the simulated radio, over standard
          input and output
  board   shows what the newmodem on a board at SERIAL_PORT says, and connects
          its radio to COMMAND, which runs `lend` in the right place; the board
          registers as SIM and pings ADDRESS. Without COMMAND it
          does so with its own radio, and transmits";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    if let [command @ ("sib1" | "connect"), station, listen, offset, centre, ref file @ ..] = args[..] {
        let (Ok(offset), Ok(centre_hz), [] | [_]) = (offset.parse(), centre.parse(), file) else {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        };
        let then = if command == "connect" { Then::Connect } else { Then::Stop };
        return finish(sib1(station, listen, offset, centre_hz, file.first().copied(), then, None));
    }
    match args[..] {
        ["ping", station, listen, offset, centre, card, address, ref storm @ ..] if storm.len() != 1 && storm.len() < 3 => {
            let (Ok(offset), Ok(centre_hz), Ok(address)) = (offset.parse(), centre.parse(), address.parse::<Ipv4Addr>())
            else {
                eprintln!("{USAGE}");
                return ExitCode::from(2);
            };
            let Some(sim) = std::fs::read_to_string(card).ok().and_then(|s| read_sim(&s)) else {
                eprintln!("newmodem: no SIM card in {card}");
                return ExitCode::from(2);
            };
            let storm = match *storm {
                [file, level] => match (std::fs::read(file), level.parse()) {
                    (Ok(bytes), Ok(level)) => Some((bytes, level)),
                    _ => {
                        eprintln!("newmodem: cannot read {file}, or {level} is no number");
                        return ExitCode::from(2);
                    }
                },
                _ => None,
            };
            return finish(sib1(station, listen, offset, centre_hz, None, Then::Ping(sim, address.octets()), storm));
        }
        ["lend", station, listen] => return finish(lend(station, listen).map(|()| true)),
        ["board", port, card, address, ref command @ ..] => {
            let sim = std::fs::read_to_string(card).ok().and_then(|s| read_sim(&s));
            let (Some(sim), Ok(address)) = (sim, address.parse::<Ipv4Addr>()) else {
                eprintln!("newmodem: no SIM card in {card}, or {address} is no address");
                return ExitCode::from(2);
            };
            let card = remote::card(&sim, address.octets());
            if command.is_empty() {
                return finish(on_air(port, &card).map(|()| true).map_err(Error::from));
            }
            return finish(board(port, &card, command).map(|()| true).map_err(Error::from));
        }
        _ => {}
    }
    if let ["capture", station, listen, offset, length, file] = args[..] {
        let (Ok(offset), Ok(length)) = (offset.parse(), length.parse()) else {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        };
        return finish(capture(station, listen, offset, length, file));
    }
    let (station, listen, offset, count, file) = match args[..] {
        ["scan", station, listen, offset] => (station, listen, offset.parse(), Ok(1), None),
        ["scan", station, listen, offset, count] => (station, listen, offset.parse(), count.parse(), None),
        ["record", station, listen, offset, file] => (station, listen, offset.parse(), Ok(1), Some(file)),
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let (Ok(offset), Ok(count)) = (offset, count) else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    finish(scan(station, listen, offset, count, file))
}

fn finish(result: Result<bool, Error>) -> ExitCode {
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

fn capture(station: &str, listen: &str, offset: i16, length: usize, file: &str) -> Result<bool, Error> {
    let mut radio = SimulatedRadio::connect(station, listen)?;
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

fn sib1(
    station: &str,
    listen: &str,
    offset: i16,
    centre_hz: u32,
    file: Option<&str>,
    then: Then,
    storm: Option<(Vec<u8>, f64)>,
) -> Result<bool, Error> {
    let radio = Storm::new(SimulatedRadio::connect(station, listen)?, storm);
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
    });
    match back {
        Ok(back) => {
            println!("{back} of {} pings came back", trial::PINGS);
            Ok(back > 0)
        }
        Err(e) => failed(e),
    }
}

/// Tells why the phone did not go on. Only a broken radio is an error.
fn failed(why: phone::Error<Error>) -> Result<bool, Error> {
    match why {
        phone::Error::Radio(e) => Err(e),
        why => {
            println!("{why}");
            Ok(false)
        }
    }
}

/// A radio that also hears what else is on the air.
struct Storm {
    radio: SimulatedRadio,
    noise: Vec<Sample>,
    decibels: f64,
    /// Strength of the cell: the loudest symbol so far.
    cell: f64,
    /// Strength of the quiet moments in `noise`.
    quiet: f64,
    /// Where in `noise` it starts, which is somewhere else every time.
    from: usize,
}

impl Storm {
    fn new(radio: SimulatedRadio, storm: Option<(Vec<u8>, f64)>) -> Self {
        let (bytes, decibels) = storm.unwrap_or_default();
        let part = |b: &[u8]| i16::from_le_bytes([b[0], b[1]]);
        let noise: Vec<Sample> = bytes.chunks_exact(4).map(|b| Sample::new(part(b), part(&b[2..]))).collect();
        let mut levels: Vec<f64> = noise.chunks_exact(512).map(strength).collect();
        levels.sort_by(f64::total_cmp);
        let quiet = levels.get(levels.len() / 4).copied().unwrap_or(1.0);
        let from = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |t| t.as_micros() as usize);
        Self { radio, noise, decibels, cell: 0.0, quiet, from }
    }
}

/// Root of the mean power.
fn strength(x: &[Sample]) -> f64 {
    let power: f64 = x.iter().map(|s| (s.re as f64).powi(2) + (s.im as f64).powi(2)).sum();
    (power / x.len() as f64).sqrt()
}

impl Radio for Storm {
    type Error = Error;

    fn now(&self) -> SampleTime {
        self.radio.now()
    }

    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Error> {
        self.radio.receive(at, burst)?;
        if self.noise.is_empty() {
            return Ok(());
        }
        self.cell = burst.chunks_exact(512).map(strength).fold(self.cell, f64::max);
        let loud = self.cell * 10f64.powf(-self.decibels / 20.0) / self.quiet;
        for (n, s) in burst.iter_mut().enumerate() {
            let q = self.noise[(self.from + at.0 as usize + n) % self.noise.len()];
            // Half the volume, to leave room for the bursts.
            let part = |s: i16, q: i16| ((s as f64 + loud * q as f64) / 2.0).clamp(-32_768.0, 32_767.0) as i16;
            *s = Sample::new(part(s.re, q.re), part(s.im, q.im));
        }
        Ok(())
    }

    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Error> {
        self.radio.transmit(at, burst)
    }
}

/// What to do with a cell whose SIB1 was read.
enum Then {
    Stop,
    Connect,
    Ping(Sim, [u8; 4]),
}

/// Reads a SIM card from its file.
fn read_sim(text: &str) -> Option<Sim> {
    let mut lines = text.split_whitespace();
    let identity = lines.next()?;
    let mut key = || Some(u128::from_str_radix(lines.next()?, 16).ok()?.to_be_bytes());
    Sim::new(identity, key()?, key()?)
}

/// Standard input and output.
struct Pipe;

impl Line for Pipe {
    type Error = io::Error;
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<()> {
        io::stdin().read_exact(bytes)
    }
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut out = io::stdout().lock();
        out.write_all(bytes)?;
        out.flush()
    }
}

fn lend(station: &str, listen: &str) -> Result<(), Error> {
    let mut radio = SimulatedRadio::connect(station, listen)?;
    match remote::serve(&mut radio, &mut Pipe, |e| eprintln!("radio: {e}")) {
        Err(e) if e.kind() != io::ErrorKind::UnexpectedEof => Err(e.into()),
        _ => Ok(()),
    }
}

/// The settings last as long as the port is open.
fn set_up(port: &str) -> io::Result<()> {
    let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
    Command::new("stty").args([flag, port, "raw", "-echo"]).status().map(|_| ())
}

/// Has the board register with its own radio, and shows what it says until it
/// is done.
fn on_air(port: &str, card: &[u8]) -> io::Result<()> {
    let mut board = File::options().read(true).write(true).open(port)?;
    set_up(port)?;
    board.write_all(b"UN")?;
    let (mut byte, mut line) = ([0], Vec::new());
    while line != b"END\r" {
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

/// Passes requests from the board to the command and all answers back. What
/// is no request is text.
fn board(port: &str, card: &[u8], command: &[&str]) -> io::Result<()> {
    let mut from_board = File::options().read(true).write(true).open(port)?;
    let mut to_board = from_board.try_clone()?;
    let mut card_to_board = from_board.try_clone()?;
    set_up(port)?;
    let mut child = Command::new(command[0]).args(&command[1..]).stdin(Stdio::piped()).stdout(Stdio::piped()).spawn()?;
    let (Some(mut to_radio), Some(mut from_radio)) = (child.stdin.take(), child.stdout.take()) else {
        return Err(io::Error::other("no pipes"));
    };
    // Has the firmware use the radio it is lent.
    card_to_board.write_all(b"L")?;
    thread::spawn(move || io::copy(&mut from_radio, &mut to_board));

    let mut byte = [0];
    let mut request = Vec::new();
    loop {
        from_board.read_exact(&mut byte)?;
        if byte != [remote::MARK] {
            io::stdout().write_all(&byte)?;
            io::stdout().flush()?;
            continue;
        }
        request.clear();
        request.push(remote::MARK);
        from_board.read_exact(&mut byte)?;
        request.extend(byte);
        if byte == *b"S" {
            // No samples are on their way, as the board waits for each answer.
            card_to_board.write_all(card)?;
            continue;
        }
        if byte != *b"N" {
            let mut place = [0; 12];
            from_board.read_exact(&mut place)?;
            request.extend(place);
            if byte == *b"T" {
                let length = place[8..].iter().rev().fold(0, |n, &b| n << 8 | b as usize);
                let mut samples = vec![0; 4 * length.min(MAX_BURST)];
                from_board.read_exact(&mut samples)?;
                request.extend(samples);
            }
        }
        to_radio.write_all(&request)?;
        to_radio.flush()?;
    }
}

fn scan(station: &str, listen: &str, offset: i16, count: u32, file: Option<&str>) -> Result<bool, Error> {
    let mut radio = SimulatedRadio::connect(station, listen)?;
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
