//! Tools for testing newmodem on a PC: a second base station and a forced
//! handover through its remote control, interference laid over the cell, and
//! the PC's simulated radio lent to a board.

use std::fs::File;
use std::io::{self, Read, Write};
use std::net::Ipv4Addr;
use std::process::{Command, ExitCode, Stdio};
use std::thread;
use std::time::{SystemTime, UNIX_EPOCH};

use nrwave::phone::{Carrier, Memory, Phone};
use nrwave::radio::{Radio, Sample, SampleTime, MAX_BURST};
use nrwave::remote::{self, Line};
use nrwave::stack::nas::Sim;
use nrwave::zmq::{Error, SimulatedRadio};

#[path = "../../../src/bin/shared/mod.rs"]
mod shared;
use shared::{connect, failed, finish, read_sim, sib1, Then};

const USAGE: &str = "usage: newmodem-lab storm BASE_STATION:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ SIM ADDRESS STORM DECIBELS
       newmodem-lab move BASE_STATION:PORT LISTEN:PORT OTHER:PORT LISTEN:PORT SSB_OFFSET CENTRE_HZ SIM ADDRESS CONTROL:PORT
       newmodem-lab lend BASE_STATION:PORT LISTEN:PORT
       newmodem-lab board SERIAL_PORT SIM ADDRESS COMMAND...
       newmodem-lab board SERIAL_PORT SIM ADDRESS move CONTROL_1:PORT CONTROL_2:PORT [PROGRAM...]
  storm   pings as newmodem ping does, with STORM, a recording at 7.68 MS/s of
          what else is on the air, laid over the cell with its quiet moments
          DECIBELS below it
  move    registers and pings, with a second base station on the same channel,
          12 dB weaker; after a second online it moves next to that one and
          asks the first one, at CONTROL (OCUDU's remote control), to hand it
          over
  lend    lets a newmodem elsewhere use the simulated radio, over standard
          input and output
  board   connects the radio of the board at SERIAL_PORT to COMMAND, which runs
          `lend` in the right place; the board registers as SIM and pings
          ADDRESS. With `move` the board registers by its own radio; two
          seconds after it is online PROGRAM is run with the number of the
          other cell, 1 or 2, and the base station of its cell is asked to
          hand it over to that";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let usage = || {
        eprintln!("{USAGE}");
        ExitCode::from(2)
    };
    let sim = |card: &str| {
        let sim = std::fs::read_to_string(card).ok().and_then(|s| read_sim(&s));
        if sim.is_none() {
            eprintln!("newmodem-lab: no SIM card in {card}");
        }
        sim
    };
    match args[..] {
        ["storm", station, listen, offset, centre, card, address, file, level] => {
            let (Ok(offset), Ok(centre_hz), Ok(address)) =
                (offset.parse(), centre.parse(), address.parse::<Ipv4Addr>())
            else {
                return usage();
            };
            let Some(sim) = sim(card) else { return ExitCode::from(2) };
            let (Ok(bytes), Ok(level)) = (std::fs::read(file), level.parse()) else {
                eprintln!("newmodem-lab: cannot read {file}, or {level} is no number");
                return ExitCode::from(2);
            };
            let then = Then::Ping(sim, address.octets());
            let radio = connect(station, listen, None).map(|radio| Storm::new(radio, bytes, level));
            finish(radio.and_then(|radio| sib1(radio, offset, centre_hz, None, then)))
        }
        ["move", station, listen, other, other_listen, offset, centre, card, address, control] => {
            let (Ok(offset), Ok(centre_hz), Ok(address)) =
                (offset.parse(), centre.parse(), address.parse::<Ipv4Addr>())
            else {
                return usage();
            };
            let Some(sim) = sim(card) else { return ExitCode::from(2) };
            let carrier = Carrier { centre_hz, ssb_offset: offset };
            finish(move_over([station, listen, other, other_listen], carrier, sim, address.octets(), control))
        }
        ["lend", station, listen] => finish(lend(station, listen).map(|()| true)),
        ["board", port, card, address, ref command @ ..] if !command.is_empty() => {
            let Some(sim) = sim(card) else { return ExitCode::from(2) };
            let Ok(address) = address.parse::<Ipv4Addr>() else { return usage() };
            let card = remote::card(&sim, address.octets());
            if let ["move", first, second, ref hook @ ..] = *command {
                let moving =
                    handover([first.to_string(), second.to_string()], hook.iter().map(|s| s.to_string()).collect());
                return finish(shared::on_air(port, &card, Some(moving)).map(|()| true).map_err(Error::from));
            }
            finish(board(port, &card, command).map(|()| true).map_err(Error::from))
        }
        _ => usage(),
    }
}

/// Two seconds after the board is online, has it moved to the other cell:
/// first `hook` makes that one the strong one, then the base station of its
/// cell, at one of `controls`, is told to hand it over.
fn handover(controls: [String; 2], hook: Vec<String>) -> shared::Moving {
    Box::new(move |address, cell| {
        // From cell 1 to cell 2, or back.
        let target = if cell == 1 { 2 } else { 1 };
        thread::spawn(move || {
            thread::sleep(std::time::Duration::from_secs(2));
            if let [program, arguments @ ..] = &hook[..] {
                let done = Command::new(program).args(arguments).arg(target.to_string()).status();
                println!("[{program}: {done:?}]\r");
            }
            let order = format!(
                r#"{{"cmd":"trigger_handover","serving_pci":{cell},"rnti":{address},"target_pci":{target},"plmn":"99970","tac":1}}"#
            );
            let control = &controls[if cell == 1 { 0 } else { 1 }];
            println!("[asked cell {cell} to hand over to cell {target}: {:?}]\r", ask(control, &order));
        });
    })
}

/// Registers on the first base station, pings, and has itself handed over to
/// the second one.
fn move_over(stations: [&str; 4], carrier: Carrier, sim: Sim, there: [u8; 4], control: &str) -> Result<bool, Error> {
    use nrwave::stack::nas::State;
    use nrwave::stack::net;
    use nrwave::ue::session::Event;
    /// Slots between pings, from being online to moving, and all in all.
    const PAUSE: u64 = 100;
    const BEFORE: u64 = 1_000;
    const ALL: u64 = 6_000;

    let [station, listen, other, other_listen] = stations;
    let radio = connect(station, listen, None)?.with_other(other, other_listen)?;
    let mut memory = Box::new(Memory::new());
    let mut phone = Phone::new(radio, &mut memory, carrier);
    let camped = match phone.camp() {
        Ok(camped) => camped,
        Err(e) => return failed(e),
    };
    println!("cell {}", camped.cell().pci.get());
    let identity = SystemTime::now().duration_since(UNIX_EPOCH).map_or(1, |t| t.as_nanos() as u64) >> 4;
    let mut connected = match camped.connect(sim, identity) {
        Ok(connected) => connected,
        Err(e) => return failed(e),
    };
    println!("connected, address {:#06x}", connected.cell_address());
    let (mut here, mut online, mut number, mut moved) = (None, 0, 0u16, false);
    let mut sent = Vec::new();
    let mut back = [0u32; 2];
    for time in 0..ALL {
        let mut over = false;
        let slot = connected.slot(&mut |event| match &event {
            Event::Network(State::Online(address)) => {
                (here, online) = (Some(*address), time);
                println!("{time:5} ms  {event:?}");
            }
            Event::Packet(p) => {
                if let Some(i) = net::pong(p) {
                    let took = sent.get(i as usize).map_or(0, |at| time - at);
                    println!("{time:5} ms  ping {i} came back after {took} ms");
                    back[moved as usize] += 1;
                }
            }
            Event::Released => {
                over = true;
                println!("{time:5} ms  {event:?}");
            }
            _ => println!("{time:5} ms  {event:?}"),
        });
        if let Err(e) = slot {
            return failed(e);
        }
        if over {
            break;
        }
        let Some(here) = here else { continue };
        if !moved && time >= online + BEFORE {
            moved = true;
            let address = connected.cell_address();
            let now = connected.radio().now();
            connected.radio().move_over(now);
            let answer = ask(
                control,
                &format!(
                    r#"{{"cmd":"trigger_handover","serving_pci":1,"rnti":{address},"target_pci":2,"plmn":"99970","tac":1}}"#
                ),
            );
            println!("{time:5} ms  moved; the base station says {answer:?}");
        }
        if (time - online) % PAUSE == PAUSE - 1 && connected.send(&net::ping(here, there, number)) {
            sent.push(time);
            number += 1;
        }
    }
    println!(
        "{} pings sent; {} came back before the move, {} after, on address {:#06x}",
        number,
        back[0],
        back[1],
        connected.cell_address()
    );
    connected.linger(20).map(|()| back[1] > 0).or_else(failed)
}

/// Sends one command to a base station's remote control, a WebSocket, and
/// returns its answer.
fn ask(control: &str, command: &str) -> io::Result<String> {
    use std::net::TcpStream;
    let mut stream = TcpStream::connect(control)?;
    stream.set_read_timeout(Some(std::time::Duration::from_secs(2)))?;
    write!(
        stream,
        "GET / HTTP/1.1\r\nHost: {control}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n\
         Sec-WebSocket-Key: bmV3bW9kZW0gYXNrcyBvbmNl\r\nSec-WebSocket-Version: 13\r\n\r\n"
    )?;
    // The answer to the greeting ends with an empty line.
    let mut seen = Vec::new();
    while !seen.ends_with(b"\r\n\r\n") {
        let mut byte = [0];
        stream.read_exact(&mut byte)?;
        seen.push(byte[0]);
    }
    // One text frame, masked with zeros, which leaves it as it is.
    let mut frame = vec![0x81];
    match command.len() {
        n @ 0..126 => frame.push(0x80 | n as u8),
        n => {
            frame.push(0x80 | 126);
            frame.extend((n as u16).to_be_bytes());
        }
    }
    frame.extend([0; 4]);
    frame.extend(command.as_bytes());
    stream.write_all(&frame)?;
    let mut head = [0; 2];
    stream.read_exact(&mut head)?;
    let length = match head[1] & 0x7f {
        126 => {
            let mut long = [0; 2];
            stream.read_exact(&mut long)?;
            u16::from_be_bytes(long) as usize
        }
        n => n as usize,
    };
    let mut body = vec![0; length];
    stream.read_exact(&mut body)?;
    Ok(String::from_utf8_lossy(&body).into_owned())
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
    fn new(radio: SimulatedRadio, bytes: Vec<u8>, decibels: f64) -> Self {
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

    fn sample_rate_hz(&self) -> u32 {
        self.radio.sample_rate_hz()
    }

    fn shift(&mut self, hz: i32) -> Result<bool, Error> {
        self.radio.shift(hz)
    }

    fn set_sample_rate_hz(&mut self, hz: u32) -> Result<bool, Error> {
        self.radio.set_sample_rate_hz(hz)
    }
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
    let mut radio = connect(station, listen, None)?;
    match remote::serve(&mut radio, &mut Pipe, |e| eprintln!("radio: {e}")) {
        Err(e) if e.kind() != io::ErrorKind::UnexpectedEof => Err(e.into()),
        _ => Ok(()),
    }
}

/// Passes requests from the board to the command and all answers back. What
/// is no request is text.
fn board(port: &str, card: &[u8], command: &[&str]) -> io::Result<()> {
    let mut from_board = File::options().read(true).write(true).open(port)?;
    let mut to_board = from_board.try_clone()?;
    let mut card_to_board = from_board.try_clone()?;
    shared::set_up(port)?;
    let mut child =
        Command::new(command[0]).args(&command[1..]).stdin(Stdio::piped()).stdout(Stdio::piped()).spawn()?;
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
