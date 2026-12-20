//! Tests newmodem over the air, with the radio of an ESP32-S3 that runs
//! `firmware`.

use std::fs::File;
use std::io::{self, Read, Write};
use std::process::{Command, ExitCode};

use nrwave::phy::grid::{Slot, Tuning, RECORDING};
use nrwave::phy::pdcch::{Announcement, Region, Rnti};
use nrwave::phy::resample::{output_len, resample};
use nrwave::phy::search::{Cell, Search};
use nrwave::phy::{EARLY, FRAME, SLOT};
use nrwave::radio::{Sample, MAX_BURST};
use nrwave::stack::sib1::Sib1;
use nrwave::ue::Receiver;

const USAGE: &str = "usage: air ring CAPTURE SSB_OFFSET CENTRE_HZ FILE
       air frames CAPTURE SSB_OFFSET CENTRE_HZ FILE
       air levels SERIAL_PORT CENTRE_HZ
       air record SERIAL_PORT CENTRE_HZ GAIN COUNT FILE
       air convert QUIET FILE
       air storm QUIET SLOT FRAME SSB_OFFSET CENTRE_HZ
       air camp SERIAL_PORT ROUNDS
       air peek SERIAL_PORT ADDRESS...
       air offsets SSB_OFFSET CENTRE_HZ FILE...
       air listen SERIAL_PORT SSB_OFFSET CENTRE_HZ GAIN TRIES [FILE]
  ring    makes a signal for the LibreSDR to repeat, out of a capture that
          starts with a frame: the slots with the synchronisation block and SIB1
  frames  does the same with two whole frames, to be repeated at 6.5536 MS/s.
          Apart from its frame number that is the cell as it was
  levels  records at every gain, and tells how strong the signal was
  peek    shows registers of the board, with addresses in hexadecimal, before
          and after the radio is brought up
  record  saves COUNT recordings of 1 ms, one after the other
  convert brings what `record` saved to 7.68 MS/s
  storm   lays the recorded SLOT with SIB1 over each recording in QUIET, made
          with `record` while the cell was silent, at falling strength, and
          counts how often it can still be read. FRAME holds the cell's block
  camp    has the board find the cell and read its SIB1 all by itself, and
          shows what it says
  offsets measures how much higher the cell is than the LibreSDR that made the
          recordings (`firmware/hear.exs`) is tuned
  listen  finds the cell that repeats it, and reads its SIB1; saves what it
          records as FILE1, FILE2 and so on";

/// Samples that the LibreSDR repeats, and how long that takes in ticks of the
/// board's clock, as a fraction.
const RING: usize = 131_072;
const RING_TICKS: (u64, u64) = (819_200, 3);
/// Most samples the board records at once.
const LONGEST: usize = 16_383;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let result = match args[..] {
        ["ring", capture, offset, centre, file] => match (offset.parse(), centre.parse()) {
            (Ok(offset), Ok(centre)) => ring(capture, offset, centre, file),
            _ => return usage(),
        },
        ["frames", capture, offset, centre, file] => match (offset.parse(), centre.parse()) {
            (Ok(offset), Ok(centre)) => frames(capture, offset, centre, file),
            _ => return usage(),
        },
        ["levels", port, centre] => match centre.parse() {
            Ok(centre) => levels(port, centre),
            _ => return usage(),
        },
        ["record", port, centre, gain, count, file] => match (centre.parse(), gain.parse(), count.parse()) {
            (Ok(centre), Ok(gain), Ok(count)) => record(port, centre, gain, count, file),
            _ => return usage(),
        },
        ["convert", from, to] => convert(from, to),
        ["storm", quiet, slot, frame, offset, centre] => match (offset.parse(), centre.parse()) {
            (Ok(offset), Ok(centre)) => storm(quiet, slot, frame, offset, centre),
            _ => return usage(),
        },
        ["camp", port, rounds] => match rounds.parse() {
            Ok(rounds) => camp(port, rounds),
            Err(_) => return usage(),
        },
        ["peek", port, ref places @ ..] => peek(port, places),
        ["offsets", offset, centre, ref files @ ..] => match (offset.parse(), centre.parse()) {
            (Ok(offset), Ok(centre)) => offsets(offset, centre, files),
            _ => return usage(),
        },
        ["listen", port, offset, centre, gain, tries, ref file @ ..] if file.len() < 2 => {
            match (offset.parse(), centre.parse(), gain.parse(), tries.parse()) {
                (Ok(o), Ok(c), Ok(g), Ok(t)) => listen(port, o, c, g, t, file.first().copied()),
                _ => return usage(),
            }
        }
        _ => return usage(),
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => {
            println!("nothing found");
            ExitCode::FAILURE
        }
        Err(e) => {
            eprintln!("air: {e}");
            ExitCode::FAILURE
        }
    }
}

fn usage() -> ExitCode {
    eprintln!("{USAGE}");
    ExitCode::from(2)
}

fn ring(capture: &str, offset: i16, centre_hz: u32, file: &str) -> io::Result<bool> {
    let bytes = std::fs::read(capture)?;
    let part = |b: &[u8]| i16::from_le_bytes([b[0], b[1]]);
    let samples: Vec<Sample> = bytes.chunks_exact(4).map(|b| Sample::new(part(b), part(&b[2..]))).collect();
    let mut search = Box::new(Search::new(offset));
    let Some((first, cell)) =
        samples.chunks_exact(FRAME).enumerate().find_map(|(i, f)| Some((i, search.in_recording(&f[..2 * SLOT])?)))
    else {
        return Ok(false);
    };
    println!("frame {first} of the capture: {cell:?}");
    let Some(region) = Region::new(&cell, offset) else { return Ok(false) };
    let tuning = Tuning::new(centre_hz, 0);
    let mut receiver = Box::new(Receiver::new());
    let found = (0..samples.len() / SLOT - 1).find(|&slot| {
        let recording = samples[slot * SLOT..][..RECORDING].try_into().expect("a slot");
        slot % 10 == 1 && receiver.in_recording(recording, 1, &region, tuning).is_some()
    });
    let Some(slot) = found else { return Ok(false) };
    // The frame of SIB1, if it has a block too.
    let start = (slot - 1) * SLOT;
    let pair = &samples[start..start + 2 * SLOT];
    let Some(cell) = search.in_recording(pair) else { return Ok(false) };
    println!("SIB1 in slot {slot} of the capture: {cell:?}");
    let peak = pair.iter().flat_map(|s| [s.re, s.im]).map(|v| v.unsigned_abs()).max().unwrap_or(1).max(1);
    let mut out = Vec::with_capacity(8 * RING);
    for s in pair.iter().cycle().take(RING) {
        let part = |v: i16| (v as i32 * 1_448 / peak as i32) as u64 & 0xfff;
        out.extend((part(s.re) | part(s.im) << 12).to_le_bytes());
    }
    std::fs::write(file, out)?;
    Ok(true)
}

fn frames(capture: &str, offset: i16, centre_hz: u32, file: &str) -> io::Result<bool> {
    let samples = load(capture)?;
    let mut search = Box::new(Search::new(offset));
    let mut receiver = Box::new(Receiver::new());
    let tuning = Tuning::new(centre_hz, 0);
    // Whole pairs of frames with a block and SIB1.
    let pair = samples.chunks_exact(FRAME).enumerate().find_map(|(i, frame)| {
        let cell = search.in_recording(&frame[..2 * SLOT])?;
        let region = Region::new(&cell, offset)?;
        let slot = frame[SLOT - EARLY..][..RECORDING].try_into().expect("a slot");
        receiver.in_recording(slot, 1, &region, tuning)?;
        println!("frame {i} of the capture: {cell:?}");
        samples[i * FRAME..].get(..2 * FRAME)
    });
    let Some(pair) = pair else { return Ok(false) };
    // 131,072 for 153,600: one comes out at every 75/64 that go in.
    let sinc = |x: f64| if x == 0.0 { 1.0 } else { (x * std::f64::consts::PI).sin() / (x * std::f64::consts::PI) };
    let out: Vec<(f64, f64)> = (0..RING)
        .map(|n| {
            let at = n as f64 * 75.0 / 64.0;
            (-23..=24).fold((0.0, 0.0), |(re, im), i| {
                let k = at.floor() as i64 + i;
                let x = k as f64 - at;
                let tap = 64.0 / 75.0 * sinc(x * 64.0 / 75.0) * (0.54 + 0.46 * (x / 24.5 * std::f64::consts::PI).cos());
                let s = pair[k.rem_euclid(pair.len() as i64) as usize];
                (re + tap * s.re as f64, im + tap * s.im as f64)
            })
        })
        .collect();
    let peak = out.iter().flat_map(|s| [s.0.abs(), s.1.abs()]).fold(1.0, f64::max);
    let part = |v: f64| (v * 1_448.0 / peak).round() as i32 as u64 & 0xfff;
    let words = out.iter().flat_map(|s| (part(s.0) | part(s.1) << 12).to_le_bytes());
    std::fs::write(file, words.collect::<Vec<u8>>())?;
    Ok(true)
}

/// The radio of the board.
struct Board(File);

/// What the board recorded.
struct Recording {
    /// Time of the first sample.
    at: u64,
    gain: u32,
    samples: Vec<Sample>,
}

impl Board {
    fn connect(port: &str) -> io::Result<Self> {
        let file = File::options().read(true).write(true).open(port)?;
        let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
        Command::new("stty").args([flag, port, "raw", "-echo"]).status()?;
        Ok(Self(file))
    }

    fn open(port: &str) -> io::Result<Self> {
        let mut s = Self::connect(port)?;
        s.start()?;
        Ok(s)
    }

    /// Brings the radio up.
    fn start(&mut self) -> io::Result<()> {
        let s = self;
        s.0.write_all(b"U")?;
        let mut line = Vec::new();
        while !line.ends_with(b"up\r\n") {
            let mut byte = [0];
            s.0.read_exact(&mut byte)?;
            line.extend(byte);
            io::stdout().write_all(&byte)?;
            io::stdout().flush()?;
        }
        Ok(())
    }

    fn peek(&mut self, at: u32) -> io::Result<u32> {
        self.0.write_all(b"P")?;
        self.0.write_all(&at.to_le_bytes())?;
        let mut value = [0; 4];
        self.0.read_exact(&mut value)?;
        Ok(u32::from_le_bytes(value))
    }

    fn record(&mut self, centre_hz: u32, gain: u8, count: usize, at: u64) -> io::Result<Recording> {
        let mut ask = vec![b'R'];
        ask.extend((centre_hz.div_euclid(1_000_000) as u16).to_le_bytes());
        ask.extend((centre_hz.rem_euclid(1_000_000) as i32 / 1_000).to_le_bytes()[..2].iter());
        ask.push(gain);
        ask.extend((count as u16).to_le_bytes());
        ask.extend(at.to_le_bytes());
        self.0.write_all(&ask)?;
        let mut head = [0; 17];
        self.0.read_exact(&mut head[..1])?;
        if head[0] != b'A' {
            // It has something to say.
            let mut text = vec![head[0]];
            Read::by_ref(&mut self.0).take(300).read_to_end(&mut text)?;
            return Err(io::Error::other(String::from_utf8_lossy(&text).into_owned()));
        }
        self.0.read_exact(&mut head[1..])?;
        let word = |i: usize| u32::from_le_bytes(head[i..i + 4].try_into().expect("4 bytes"));
        let length = word(13) as usize;
        if length != count {
            return Err(io::Error::other(format!(
                "the board recorded {length} samples instead of {count}, state {:#010x}",
                word(9)
            )));
        }
        let mut bytes = vec![0; 4 * length];
        self.0.read_exact(&mut bytes)?;
        let part = |v: u32| ((v << 6) as u16) as i16;
        let samples = bytes.chunks_exact(4).map(|b| {
            let w = u32::from_le_bytes(b.try_into().expect("4 bytes"));
            Sample::new(part(w >> 10 & 0x3ff), part(w & 0x3ff))
        });
        let samples = samples.collect();
        Ok(Recording { at: word(1) as u64 | (word(5) as u64) << 32, gain: word(9), samples })
    }
}

impl Recording {
    fn mean(&self) -> (f64, f64) {
        let n = self.samples.len() as f64;
        let sum = |f: fn(&Sample) -> i16| self.samples.iter().map(|s| f(s) as f64).sum::<f64>() / n;
        (sum(|s| s.re), sum(|s| s.im))
    }

    /// Size of the signal around its mean, as root mean square, in steps of
    /// the 10-bit converter, and the part of it that hit the limits.
    fn level(&self) -> (f64, f64) {
        let (re, im) = self.mean();
        let n = self.samples.len() as f64;
        let power: f64 = self.samples.iter().map(|s| (s.re as f64 - re).powi(2) + (s.im as f64 - im).powi(2)).sum();
        let edge = |v: i16| !(-510 * 64..=510 * 64).contains(&(v as i32));
        let limited = self.samples.iter().filter(|s| edge(s.re) || edge(s.im)).count();
        ((power / n).sqrt() / 64.0, limited as f64 / n)
    }

    /// Takes the mean away, turns the frequency down by `hz` and converts to
    /// the rate of the library.
    fn converted(&self, hz: f64) -> Vec<Sample> {
        let (re, im) = self.mean();
        let turned: Vec<Sample> = self
            .samples
            .iter()
            .enumerate()
            .map(|(n, s)| {
                let (sin, cos) = (-hz * n as f64 / 16e6 * std::f64::consts::TAU).sin_cos();
                let (x, y) = (s.re as f64 - re, s.im as f64 - im);
                Sample::new((x * cos - y * sin) as i16, (x * sin + y * cos) as i16)
            })
            .collect();
        let mut out = vec![Sample::ZERO; output_len(turned.len()).min(MAX_BURST)];
        resample(&turned, &mut out);
        out
    }
}

fn peek(port: &str, places: &[&str]) -> io::Result<bool> {
    let mut board = Board::connect(port)?;
    let show = |board: &mut Board| {
        for place in places {
            let at = u32::from_str_radix(place, 16).map_err(io::Error::other)?;
            println!("{at:08x}: {:08x}", board.peek(at)?);
        }
        io::Result::Ok(())
    };
    show(&mut board)?;
    board.start()?;
    show(&mut board)?;
    Ok(true)
}

fn camp(port: &str, rounds: u8) -> io::Result<bool> {
    let mut board = Board::open(port)?;
    board.0.write_all(&[b'C', rounds])?;
    let mut text = Vec::new();
    while !text.ends_with(b"END\r\n") {
        let mut byte = [0];
        board.0.read_exact(&mut byte)?;
        text.extend(byte);
        io::stdout().write_all(&byte)?;
        io::stdout().flush()?;
    }
    Ok(text.windows(7).any(|w| w == b"network"))
}

/// Samples after which the signal of `ring` repeats.
const REPEAT: usize = 2 * SLOT;

fn offsets(offset: i16, centre_hz: u32, files: &[&str]) -> io::Result<bool> {
    let mut search = Box::new(Search::new(offset));
    let mut found = Vec::new();
    for file in files {
        let bytes = std::fs::read(file)?;
        let words: Vec<u64> =
            bytes.chunks_exact(8).map(|b| u64::from_le_bytes(b.try_into().expect("8 bytes"))).collect();
        // The longest piece with nothing missing, by the counter in each.
        let count = |w: u64| (w >> 48) as u16 & 0x3fff;
        let next = |a: &u64, b: &u64| (count(*a) + 1) & 0x3fff == count(*b);
        let words = words.chunk_by(next).max_by_key(|c| c.len()).unwrap_or(&[]);
        if words.len() < REPEAT + SLOT / 4 {
            println!("{file}: only {} samples in a row", words.len());
            continue;
        }
        let part = |v: u64| ((v << 4) as u16) as i16;
        let x = words.iter().map(|&w| Sample::new(part(w), part(w >> 12))).collect();
        // Without its mean, which can be larger than the signal.
        let whole = Recording { at: 0, gain: 0, samples: x };
        let (re, im) = whole.mean();
        let less = |v: i16, mean: f64| (v as f64 - mean).clamp(-32_768.0, 32_767.0) as i16;
        let x: Vec<Sample> = whole.samples.iter().map(|s| Sample::new(less(s.re, re), less(s.im, im))).collect();
        // Each block tells the offset roughly.
        let rough: Vec<i32> =
            x.chunks(SLOT + SLOT / 2).filter_map(|x| Some(search.in_recording(x)?.frequency_offset_hz)).collect();
        if rough.is_empty() {
            continue;
        }
        let mean = rough.iter().sum::<i32>() as f64 / rough.len() as f64;
        // How far the signal has turned when it repeats tells it finely, but
        // for whole turns.
        let (mut re, mut im, mut power) = (0.0, 0.0, 0.0);
        for (a, b) in x.iter().zip(&x[REPEAT..]) {
            let (ar, ai, br, bi) = (a.re as f64, a.im as f64, b.re as f64, b.im as f64);
            re += br * ar + bi * ai;
            im += bi * ar - br * ai;
            power += ((ar * ar + ai * ai) * (br * br + bi * bi)).sqrt();
        }
        let turn_hz = 7.68e6 / REPEAT as f64;
        let part = im.atan2(re) / std::f64::consts::TAU;
        let fine = ((mean / turn_hz - part).round() + part) * turn_hz;
        println!("{file}: rough {rough:?}, fine {fine:.1} Hz, likeness {:.2}", re.hypot(im) / power);
        found.push(fine);
    }
    if found.is_empty() {
        return Ok(false);
    }
    found.sort_by(f64::total_cmp);
    let middle = found[found.len() / 2];
    println!(
        "{} of {} recordings, middle {middle:.1} Hz ({:.3} ppm), from {:.1} to {:.1}",
        found.len(),
        files.len(),
        middle / centre_hz as f64 * 1e6,
        found[0],
        found[found.len() - 1]
    );
    Ok(true)
}

fn load(file: &str) -> io::Result<Vec<Sample>> {
    let part = |b: &[u8]| i16::from_le_bytes([b[0], b[1]]);
    Ok(std::fs::read(file)?.chunks_exact(4).map(|b| Sample::new(part(b), part(&b[2..]))).collect())
}

fn convert(from: &str, to: &str) -> io::Result<bool> {
    let samples = load(from)?;
    let parts =
        samples.chunks_exact(LONGEST).flat_map(|x| Recording { at: 0, gain: 0, samples: x.to_vec() }.converted(0.0));
    std::fs::write(to, parts.flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes).collect::<Vec<u8>>())?;
    Ok(true)
}

fn storm(quiet: &str, slot: &str, frame: &str, offset: i16, centre_hz: u32) -> io::Result<bool> {
    let quiet: Vec<Vec<Sample>> = load(quiet)?
        .chunks_exact(LONGEST)
        .map(|x| Recording { at: 0, gain: 0, samples: x.to_vec() }.converted(0.0))
        .collect();
    let mut slot = load(slot)?;
    slot.resize(RECORDING, Sample::ZERO);
    let Some(cell) = Search::new(offset).in_recording(&load(frame)?) else { return Ok(false) };
    let Some(region) = Region::new(&cell, offset) else { return Ok(false) };
    let rms = |x: &[Sample]| {
        (x.iter().map(|s| (s.re as f64).hypot(s.im as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    };
    let mut levels: Vec<f64> = quiet.iter().flat_map(|q| q.chunks(512).map(rms)).collect();
    levels.sort_by(f64::total_cmp);
    let noise = levels[levels.len() / 4];
    let own = rms(&slot);
    let tuning = Tuning::new(centre_hz, 0);
    println!("quiet moments {noise:.0}, {} recordings", quiet.len());
    for db in [20, 15, 12, 10, 8, 6, 4, 2, 0] {
        let gain = noise / own * 10f64.powf(db as f64 / 20.0);
        let (mut calm, mut stormy, mut all, mut told, mut twice, mut tried) = (0, 0, 0, 0, 0, 0);
        for (i, q) in quiet.iter().enumerate() {
            for (j, from) in [0usize, 80, 160].into_iter().enumerate() {
                // The tracker is off by a little, and the phase is any.
                let hz = [-200.0, 0.0, 200.0][(i + j) % 3];
                let mix = |loud: f64, q: &[Sample]| -> Box<[Sample; RECORDING]> {
                    let x: Vec<Sample> = slot
                        .iter()
                        .zip(q)
                        .enumerate()
                        .map(|(n, (s, q))| {
                            let turn = (hz * n as f64 / 7.68e6 + i as f64 * 0.37) * std::f64::consts::TAU;
                            let (sin, cos) = turn.sin_cos();
                            let (x, y) = (s.re as f64 * gain, s.im as f64 * gain);
                            Sample::new(
                                (x * cos - y * sin + loud * q.re as f64) as i16,
                                (x * sin + y * cos + loud * q.im as f64) as i16,
                            )
                        })
                        .collect();
                    x.try_into().expect("one slot")
                };
                all += 1;
                // Without bursts: the same recordings, where they are quiet.
                let still = q.chunks(512).map(rms).fold(0.0, f64::max) < 1.6 * noise;
                let mixed = mix(1.0, &q[from..]);
                let mut receiver = Box::new(Receiver::new());
                let read = receiver.in_recording(&mixed, 1, &region, tuning).is_some();
                // If not, the next copy is added to it.
                tried += 1;
                twice += (read || {
                    let mut next = quiet[(i + 7 * (j + 1)) % quiet.len()].as_slice();
                    next = &next[from..];
                    receiver.in_recording(&mix(1.0, next), 1, &region, tuning).is_some()
                }) as u32;
                let mut grid = Box::new(Slot::ZERO);
                grid.load(&mixed, 0..region.symbols(), tuning);
                told += region
                    .find(&grid, 1, Rnti::SYSTEM, &mut [0; Announcement::BITS][..region.message_bits()])
                    .is_some() as u32;
                stormy += read as u32;
                calm += (read && still) as u32;
            }
        }
        let still = quiet.iter().filter(|q| q.chunks(512).map(rms).fold(0.0, f64::max) < 1.6 * noise).count() * 3;
        println!("{db:3} dB: {stormy:3} of {all}, with a second copy {twice} of {tried}, announcement {told:3}, in the {still} without bursts {calm}");
    }
    Ok(true)
}

fn record(port: &str, centre_hz: u32, gain: u8, count: u32, file: &str) -> io::Result<bool> {
    let mut board = Board::open(port)?;
    let mut out = File::create(file)?;
    for _ in 0..count {
        let r = board.record(centre_hz, gain, LONGEST, 0)?;
        out.write_all(&r.samples.iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes).collect::<Vec<u8>>())?;
    }
    Ok(true)
}

fn levels(port: &str, centre_hz: u32) -> io::Result<bool> {
    let mut board = Board::open(port)?;
    for gain in (0..=82).step_by(6).chain([255]) {
        // The gain changes while the first one is recorded.
        board.record(centre_hz, gain, 1_000, 0)?;
        let r = board.record(centre_hz, gain, LONGEST, 0)?;
        let ((level, limited), (re, im)) = (r.level(), r.mean());
        println!(
            "gain {gain:3} ({:#010x}): level {level:6.1}, {:.1} % at the limit, mean {:.1} {:.1}",
            r.gain,
            100.0 * limited,
            re / 64.0,
            im / 64.0
        );
    }
    Ok(true)
}

/// Output samples recorded before the slot, to try more than one timing.
const SPARE: usize = 16;

/// Reads SIB1 in a recording of slot 1. Tries frequencies around `hz`.
fn read_slot(receiver: &mut Receiver, r: &Recording, region: &Region, centre_hz: u32, hz: f64) -> Option<Sib1> {
    let tuning = Tuning::new(centre_hz, 0);
    for step in 0..17 {
        let hz = hz + ((step + 1) / 2 * 100) as f64 * if step % 2 == 0 { 1.0 } else { -1.0 };
        let x = r.converted(hz);
        for start in [SPARE, SPARE - 8, SPARE + 8] {
            let slot: &[Sample; RECORDING] = x[start..start + RECORDING].try_into().expect("long enough");
            if let Some(message) = receiver.in_recording(slot, 1, region, tuning) {
                println!("   with {hz:.0} Hz and {} samples", start as i64 - SPARE as i64);
                return Sib1::parse(message.bytes()).ok();
            }
        }
    }
    None
}

fn listen(port: &str, offset: i16, centre_hz: u32, gain: u8, tries: u32, file: Option<&str>) -> io::Result<bool> {
    let mut board = Board::open(port)?;
    let mut search = Box::new(Search::new(offset));
    let mut receiver = Box::new(Receiver::new());
    let mut saved = 0;
    let mut save = |r: &Recording| match file {
        Some(f) => std::fs::write(
            format!("{f}{}", {
                saved += 1;
                saved
            }),
            r.samples.iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes).collect::<Vec<u8>>(),
        ),
        None => Ok(()),
    };
    // The crystals disagree by up to 60 kHz; the search takes 5.
    let mut steps: Vec<f64> = (-10..=10).map(|i| i as f64 * 6_000.0).collect();
    steps.sort_by_key(|s| s.abs() as i64);
    for i in 0..tries {
        let r = board.record(centre_hz, gain, LONGEST, 0)?;
        save(&r)?;
        let (level, limited) = r.level();
        let found: Option<(f64, Cell)> =
            steps.iter().find_map(|&hz| Some((hz, search.in_recording(&r.converted(hz))?)));
        let Some((hz, cell)) = found else {
            println!("{i}: level {level:.1}, {:.1} % at the limit, no cell", 100.0 * limited);
            continue;
        };
        let hz = hz + cell.frequency_offset_hz as f64;
        println!("{i}: level {level:.1}, cell {}, {hz:.0} Hz off, {cell:?}", cell.pci.get());
        steps = vec![hz];
        let Some(region) = Region::new(&cell, offset) else { continue };
        // Slot 1, some turns of the ring later. The board's clock runs fast or
        // slow like its radio.
        let ahead = cell.frame_start as i64 + SLOT as i64 - EARLY as i64 - SPARE as i64;
        let wait = 30 * RING_TICKS.0 / RING_TICKS.1;
        let wait = wait as f64 * (1.0 - hz / centre_hz as f64);
        let later = (r.at as i64 + ahead * 25 / 12 + wait as i64) as u64;
        let r = board.record(centre_hz, gain, LONGEST, later)?;
        save(&r)?;
        if r.at > later + 4 {
            println!("   too late for SIB1");
            continue;
        }
        if let Some(message) = read_slot(&mut receiver, &r, &region, centre_hz, hz) {
            println!(
                "   SIB1: network {}, tracking area {:?}, gNB {}",
                message.plmn,
                message.tracking_area,
                message.cell >> 14
            );
            return Ok(true);
        }
        println!("   no SIB1");
    }
    Ok(false)
}
