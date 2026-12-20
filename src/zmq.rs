//! Simulated radio: trades samples with a base station over ZeroMQ, the way
//! OCUDU and OpenAirInterface do it.
//!
//! The receiver of each direction asks for samples with a one-byte request
//! and gets an array of complex `f32` back. There is no clock: time is the
//! number of samples received, and the base station only goes on when it gets
//! as many samples as it sends.
//!
//! On purpose this radio is as limited as the one in an ESP32-S3, so that a
//! phone that works here has a chance there: bursts of at most
//! [`MAX_BURST`] samples, 10 bits a part, and no receiving while sending.
//!
//! Only the part of ZeroMQ's protocol (ZMTP 3.0, no security) that this takes
//! is implemented.

use std::collections::VecDeque;
use std::fmt;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::Duration;

use crate::radio::{Radio, Sample, SampleTime, MAX_BURST};

/// What can go wrong in [`SimulatedRadio`].
#[derive(Debug)]
pub enum Error {
    /// The connection failed.
    Io(io::Error),
    /// The other side does not speak the expected protocol.
    Protocol(&'static str),
    /// The burst should have started earlier.
    TooLate {
        /// Start of the burst.
        at: SampleTime,
        /// Time now.
        now: SampleTime,
    },
    /// The burst is longer than an ESP32-S3 could handle.
    TooLong(usize),
    /// The phone would have to receive and send at once.
    Overlap(SampleTime),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "connection failed: {e}"),
            Self::Protocol(what) => write!(f, "unexpected answer: {what}"),
            Self::TooLate { at, now } => write!(f, "burst at sample {} asked for at {}", at.0, now.0),
            Self::TooLong(n) => write!(f, "burst of {n} samples, the limit is {MAX_BURST}"),
            Self::Overlap(at) => write!(f, "receiving and sending at once at sample {}", at.0),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for Error {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// Samples on their way to the base station.
#[derive(Default)]
struct Outbox {
    samples: VecDeque<Sample>,
    /// True while the base station waits for more, having got all before.
    asked: bool,
    closed: bool,
}

type SharedOutbox = Arc<(Mutex<Outbox>, Condvar)>;

/// A second base station on the same channel, for moving from one to the
/// other.
struct Other {
    downlink: TcpStream,
    outbox: SharedOutbox,
    inbox: VecDeque<[f32; 2]>,
}

/// How much weaker the cell further away is: 12 dB.
const FAR: f32 = 0.25;

/// A radio made of two TCP connections.
pub struct SimulatedRadio {
    downlink: TcpStream,
    outbox: SharedOutbox,
    /// Samples received from the base station and not used yet.
    inbox: VecDeque<[f32; 2]>,
    other: Option<Other>,
    /// From when on the other base station is the near one.
    moved: Option<SampleTime>,
    now: SampleTime,
    /// Bursts to send, in order of time, the first one perhaps partly sent.
    queue: VecDeque<(SampleTime, Vec<Sample>)>,
    /// Factor from the base station's level to 10 bits, set by the first
    /// samples that are not silent.
    gain: Option<f32>,
    /// Samples per second of the base station. `now` and the queue count
    /// those.
    native_hz: u32,
    /// Samples of the base station for one of the phone's.
    factor: u64,
    /// Low-pass filter for changing the rate by `factor`, and the last samples
    /// that went by, for it to start with.
    filter: Vec<f32>,
    history: VecDeque<[f32; 2]>,
    /// Hertz by which the phone listens and sends above the channel's centre.
    shift_hz: i32,
    /// Samples of the base station by which the phone's clock is ahead of it,
    /// so that a change of rate does not move the cell in time: the filter
    /// delays what is received.
    skew: i64,
}

/// Turns samples, one after another, by a frequency: what a mixer does.
struct Turn {
    now: [f64; 2],
    step: [f64; 2],
}

impl Turn {
    /// Down by `hz` (up if negative) at `rate`, from sample `n` on.
    fn new(hz: i32, rate: u32, n: u64) -> Option<Self> {
        if hz == 0 {
            return None;
        }
        let rate = rate as i64;
        let part = |k: i64| -std::f64::consts::TAU * (k.rem_euclid(rate)) as f64 / rate as f64;
        let (start, step) = (part(hz as i64 * (n % rate as u64) as i64), part(hz as i64));
        Some(Self { now: [start.cos(), start.sin()], step: [step.cos(), step.sin()] })
    }

    fn next(&mut self, [re, im]: [f32; 2]) -> [f32; 2] {
        let [c, s] = self.now;
        let out = [(re as f64 * c - im as f64 * s) as f32, (re as f64 * s + im as f64 * c) as f32];
        let [a, b] = self.step;
        self.now = [c * a - s * b, c * b + s * a];
        out
    }
}

/// Taps of the filter that changes the rate.
const TAPS: usize = 63;

/// A low-pass filter for `factor` times fewer samples: a windowed sinc that
/// passes 0.4 of the lower rate.
fn low_pass(factor: u64) -> Vec<f32> {
    let cutoff = 0.4 / factor as f64;
    let middle = (TAPS - 1) as f64 / 2.0;
    let taps: Vec<f64> = (0..TAPS)
        .map(|n| {
            let t = n as f64 - middle;
            let sinc = if t == 0.0 {
                2.0 * cutoff
            } else {
                (std::f64::consts::TAU * cutoff * t).sin() / (std::f64::consts::PI * t)
            };
            let window = 0.54 - 0.46 * (std::f64::consts::TAU * n as f64 / (TAPS - 1) as f64).cos();
            sinc * window
        })
        .collect();
    let sum: f64 = taps.iter().sum();
    taps.iter().map(|t| (t / sum) as f32).collect()
}

impl SimulatedRadio {
    /// Connects to the port the base station sends on and listens at
    /// `listen` for it to come and fetch what the phone sends.
    ///
    /// # Errors
    /// Fails if the base station is not there or does not speak ZeroMQ.
    pub fn connect(base_station: impl ToSocketAddrs, listen: impl ToSocketAddrs) -> Result<Self, Error> {
        let outbox = SharedOutbox::default();
        let listener = TcpListener::bind(listen)?;
        let shared = Arc::clone(&outbox);
        thread::spawn(move || serve(&listener, &shared));

        let mut downlink = TcpStream::connect(base_station)?;
        handshake(&mut downlink, "REQ")?;
        Ok(Self {
            downlink,
            outbox,
            inbox: VecDeque::new(),
            other: None,
            moved: None,
            now: SampleTime::default(),
            queue: VecDeque::new(),
            gain: None,
            native_hz: crate::phy::Waveform::NARROW.sample_rate_hz(),
            factor: 1,
            filter: Vec::new(),
            history: VecDeque::new(),
            skew: 0,
            shift_hz: 0,
        })
    }

    /// Where the phone's sample `at` is among those of the base station.
    fn native(&self, at: SampleTime) -> SampleTime {
        SampleTime((at.0 as i64 * self.factor as i64 - self.skew).max(0) as u64)
    }

    /// Samples of the base station by which the filter delays what comes in.
    fn delay(&self) -> i64 {
        if self.factor > 1 {
            (TAPS as i64 - 1) / 2
        } else {
            0
        }
    }

    /// For a base station that sends `hz` samples per second, the phone's
    /// rate at first. Lower rates are whole powers of two below it.
    pub fn at_rate(mut self, hz: u32) -> Self {
        (self.native_hz, self.factor, self.filter, self.skew) = (hz, 1, Vec::new(), 0);
        self
    }

    /// The base station's rate, from the length of its first message: OCUDU
    /// and srsRAN send a millisecond at a time. `None` if the length is not
    /// that of a rate they use. Takes no samples away.
    ///
    /// # Errors
    /// Fails if the base station does.
    pub fn sense_rate(&mut self) -> Result<Option<u32>, Error> {
        if self.inbox.is_empty() {
            Self::fetch(&mut self.downlink, &mut self.inbox)?;
        }
        let hz = self.inbox.len() as u32 * 1_000;
        let narrow = crate::phy::Waveform::NARROW.sample_rate_hz();
        Ok((hz % narrow == 0 && (hz / narrow).is_power_of_two()).then_some(hz))
    }

    /// Adds a second base station on the same channel, 12 dB weaker than the
    /// first one until [`move_over`](Self::move_over). It hears the phone
    /// as the first one does. Both have to be at their first sample.
    ///
    /// # Errors
    /// As [`connect`](Self::connect).
    pub fn with_other(mut self, base_station: impl ToSocketAddrs, listen: impl ToSocketAddrs) -> Result<Self, Error> {
        let outbox = SharedOutbox::default();
        let listener = TcpListener::bind(listen)?;
        let shared = Arc::clone(&outbox);
        thread::spawn(move || serve(&listener, &shared));
        let mut downlink = TcpStream::connect(base_station)?;
        handshake(&mut downlink, "REQ")?;
        self.other = Some(Other { downlink, outbox, inbox: VecDeque::new() });
        Ok(self)
    }

    /// From `at` on the second base station is the strong one, and the first
    /// one 12 dB weaker.
    pub fn move_over(&mut self, at: SampleTime) {
        self.moved = Some(self.native(at));
    }

    /// Lets time pass up to `until`, handing each received sample to `keep`
    /// and sending silence or queued bursts.
    fn advance(&mut self, until: SampleTime, mut keep: impl FnMut([f32; 2])) -> Result<(), Error> {
        while self.now < until {
            if self.inbox.is_empty() {
                Self::fetch(&mut self.downlink, &mut self.inbox)?;
            }
            let mut count = (until - self.now).min(self.inbox.len() as u64) as usize;
            if let Some(other) = &mut self.other {
                if other.inbox.is_empty() {
                    Self::fetch(&mut other.downlink, &mut other.inbox)?;
                }
                count = count.min(other.inbox.len());
                let moved = self.moved;
                let mut turn = Turn::new(self.shift_hz, self.native_hz, self.now.0);
                for (i, (a, b)) in self.inbox.drain(..count).zip(other.inbox.drain(..count)).enumerate() {
                    let over = moved.is_some_and(|at| self.now + i as u64 >= at);
                    let (near, far) = if over { (b, a) } else { (a, b) };
                    let s = [near[0] + FAR * far[0], near[1] + FAR * far[1]];
                    let s = turn.as_mut().map_or(s, |t| t.next(s));
                    Self::remember(&mut self.history, s);
                    keep(s);
                }
            } else {
                let mut turn = Turn::new(self.shift_hz, self.native_hz, self.now.0);
                for s in self.inbox.drain(..count) {
                    let s = turn.as_mut().map_or(s, |t| t.next(s));
                    Self::remember(&mut self.history, s);
                    keep(s);
                }
            }
            self.send_until(self.now + count as u64);
        }
        Ok(())
    }

    /// Keeps the last samples, for the filter to start with.
    fn remember(history: &mut VecDeque<[f32; 2]>, s: [f32; 2]) {
        if history.len() == TAPS {
            history.pop_front();
        }
        history.push_back(s);
    }

    /// Asks a base station for more samples.
    fn fetch(downlink: &mut TcpStream, inbox: &mut VecDeque<[f32; 2]>) -> Result<(), Error> {
        write_message(downlink, &[0])?;
        let bytes = read_message(downlink)?;
        if bytes.is_empty() || bytes.len() % 8 != 0 {
            return Err(Error::Protocol("not a whole number of samples"));
        }
        let part = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        inbox.extend(bytes.chunks_exact(8).map(|b| [part(b), part(&b[4..])]));
        Ok(())
    }

    /// Puts the samples from `now` to `until` into the outbox.
    fn send_until(&mut self, until: SampleTime) {
        let (lock, ready) = &*self.outbox;
        let mut outbox = lock.lock().expect("no panics while locked");
        let before = outbox.samples.len();
        while self.now < until {
            let left = (until - self.now) as usize;
            let count = match self.queue.front() {
                Some((at, burst)) if *at <= self.now => {
                    let sent = (self.now - *at) as usize;
                    let part = &burst[sent..(sent + left).min(burst.len())];
                    outbox.samples.extend(part);
                    let count = part.len();
                    if sent + count == burst.len() {
                        self.queue.pop_front();
                    }
                    count
                }
                next => {
                    let count = next.map_or(left, |(at, _)| left.min((*at - self.now) as usize));
                    outbox.samples.extend(std::iter::repeat_n(Sample::ZERO, count));
                    count
                }
            };
            self.now = self.now + count as u64;
        }
        if let Some(other) = &self.other {
            let (lock, ready) = &*other.outbox;
            lock.lock().expect("no panics while locked").samples.extend(outbox.samples.iter().skip(before));
            ready.notify_all();
        }
        ready.notify_all();
    }

    fn check(&self, at: SampleTime, len: usize) -> Result<(), Error> {
        if len > MAX_BURST {
            return Err(Error::TooLong(len));
        }
        if self.native(at) < self.now {
            return Err(Error::TooLate { at, now: self.now() });
        }
        Ok(())
    }

    /// The phone's samples, `factor` times fewer, from the base station's:
    /// `raw` comes right after `before`.
    fn decimate(&self, before: &VecDeque<[f32; 2]>, raw: &[[f32; 2]], count: usize) -> Vec<[f32; 2]> {
        let f = self.factor as usize;
        let mut all: Vec<[f32; 2]> = Vec::with_capacity(TAPS + raw.len());
        all.extend(std::iter::repeat_n([0.0; 2], TAPS - before.len()));
        all.extend(before.iter());
        let start = all.len();
        all.extend_from_slice(raw);
        (0..count)
            .map(|m| {
                let end = start + m * f;
                let mut y = [0.0f32; 2];
                for (k, h) in self.filter.iter().enumerate() {
                    let x = all[end - k];
                    y[0] += h * x[0];
                    y[1] += h * x[1];
                }
                y
            })
            .collect()
    }

    /// The base station's samples, `factor` times more, from the phone's.
    fn interpolate(&self, burst: &[Sample]) -> Vec<Sample> {
        let f = self.factor as usize;
        let gain = self.factor as f32;
        let stuffed: Vec<[f32; 2]> = burst
            .iter()
            .flat_map(|s| std::iter::once([s.re as f32, s.im as f32]).chain(std::iter::repeat_n([0.0; 2], f - 1)))
            .collect();
        (0..stuffed.len())
            .map(|n| {
                let mut y = [0.0f32; 2];
                for (k, h) in self.filter.iter().enumerate().take(n + 1) {
                    let x = stuffed[n - k];
                    y[0] += h * x[0];
                    y[1] += h * x[1];
                }
                let part = |v: f32| (v * gain).round().clamp(-32_768.0, 32_767.0) as i16;
                Sample::new(part(y[0]), part(y[1]))
            })
            .collect()
    }
}

impl Drop for SimulatedRadio {
    fn drop(&mut self) {
        // The base station stops for good if it gets fewer samples than it
        // sent, so it gets silence for what it sent too much.
        let owed = self.other.as_ref().map_or(0, |o| o.inbox.len()).max(self.inbox.len());
        self.send_until(self.now + owed as u64);
        for outbox in [Some(&self.outbox), self.other.as_ref().map(|o| &o.outbox)].into_iter().flatten() {
            if let Ok(guard) = outbox.0.lock() {
                let owing = |o: &mut Outbox| !(o.samples.is_empty() && o.asked);
                let waited = outbox.1.wait_timeout_while(guard, Duration::from_secs(1), owing);
                if let Ok((mut guard, _)) = waited {
                    guard.closed = true;
                }
            }
            outbox.1.notify_all();
        }
    }
}

impl Radio for SimulatedRadio {
    type Error = Error;

    fn now(&self) -> SampleTime {
        SampleTime(((self.now.0 as i64 + self.skew).max(0) as u64).div_ceil(self.factor))
    }

    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Error> {
        self.check(at, burst.len())?;
        let (f, count) = (self.factor, burst.len());
        let (at, end) = (self.native(at), self.native(at + count as u64));
        if let Some((busy, _)) = self.queue.iter().find(|(t, b)| *t < end && at < *t + b.len() as u64) {
            return Err(Error::Overlap(*busy));
        }
        self.advance(at, |_| {})?;
        let before = self.history.clone();
        let mut raw = Vec::with_capacity(count * f as usize);
        self.advance(end, |s| raw.push(s))?;
        if f > 1 {
            raw = self.decimate(&before, &raw, count);
        }

        let peak = raw.iter().flatten().fold(0.0f32, |p, v| p.max(v.abs()));
        if self.gain.is_none() && peak > 0.0 {
            // Leave 6 dB for later, stronger symbols.
            self.gain = Some(256.0 / peak);
        }
        let gain = self.gain.unwrap_or(0.0);
        // 10 bits, at the top of 16.
        let convert = |v: f32| ((v * gain).round().clamp(-512.0, 511.0) as i16) << 6;
        for (out, [re, im]) in burst.iter_mut().zip(raw) {
            *out = Sample::new(convert(re), convert(im));
        }
        Ok(())
    }

    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Error> {
        self.check(at, burst.len())?;
        let native;
        let burst = if self.factor > 1 {
            native = self.interpolate(burst);
            &native[..]
        } else {
            burst
        };
        let at = self.native(at);
        let turned;
        let burst = match Turn::new(-self.shift_hz, self.native_hz, at.0) {
            Some(mut turn) => {
                let part = |v: f32| v.round().clamp(-32_768.0, 32_767.0) as i16;
                turned = burst
                    .iter()
                    .map(|s| turn.next([s.re as f32, s.im as f32]))
                    .map(|[re, im]| Sample::new(part(re), part(im)))
                    .collect::<Vec<_>>();
                &turned[..]
            }
            None => burst,
        };
        let place = self.queue.partition_point(|(t, _)| *t < at);
        let end = at + burst.len() as u64;
        let clear_before = place == 0 || {
            let (t, b) = &self.queue[place - 1];
            *t + b.len() as u64 <= at
        };
        if !clear_before || self.queue.get(place).is_some_and(|(t, _)| *t < end) {
            return Err(Error::Overlap(at));
        }
        self.queue.insert(place, (at, burst.to_vec()));
        Ok(())
    }

    fn sample_rate_hz(&self) -> u32 {
        self.native_hz / self.factor as u32
    }

    fn shift(&mut self, hz: i32) -> Result<bool, Error> {
        self.shift_hz = hz;
        Ok(true)
    }

    fn set_sample_rate_hz(&mut self, hz: u32) -> Result<bool, Error> {
        if hz == 0 || self.native_hz % hz != 0 || !(self.native_hz / hz).is_power_of_two() {
            return Ok(false);
        }
        let before = self.delay();
        self.factor = (self.native_hz / hz) as u64;
        self.filter = if self.factor > 1 { low_pass(self.factor) } else { Vec::new() };
        self.skew += before - self.delay();
        Ok(true)
    }
}

/// Answers the base station's requests for samples, one connection at a time.
fn serve(listener: &TcpListener, outbox: &SharedOutbox) {
    for stream in listener.incoming() {
        // A base station that goes away may come back.
        let _ = stream.map_err(Error::from).and_then(|mut s| serve_one(&mut s, outbox));
        if outbox.0.lock().map_or(true, |o| o.closed) {
            return;
        }
    }
}

fn serve_one(stream: &mut TcpStream, outbox: &SharedOutbox) -> Result<(), Error> {
    handshake(stream, "REP")?;
    loop {
        read_message(stream)?;
        let (lock, ready) = &**outbox;
        let mut bytes = Vec::new();
        {
            let mut guard = lock.lock().expect("no panics while locked");
            guard.asked = true;
            ready.notify_all();
            let wait = |o: &mut Outbox| o.samples.is_empty() && !o.closed;
            let mut guard = ready.wait_while(guard, wait).expect("no panics while locked");
            if guard.closed {
                return Ok(());
            }
            guard.asked = false;
            let count = guard.samples.len().min(MAX_BURST);
            for s in guard.samples.drain(..count) {
                // 10 bits leave the phone, full scale is 1.
                for v in [s.re, s.im] {
                    bytes.extend(((v >> 6) as f32 / 512.0).to_le_bytes());
                }
            }
        }
        write_message(stream, &bytes)?;
    }
}

const MORE: u8 = 1;
const LONG: u8 = 2;
const COMMAND: u8 = 4;

/// Opens a connection: both sides say hello and name their socket type.
fn handshake(stream: &mut TcpStream, socket_type: &str) -> Result<(), Error> {
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(Duration::from_secs(5)))?;
    let mut hello = [0u8; 64];
    hello[0] = 0xff;
    hello[9] = 0x7f;
    hello[10] = 3; // version 3.0
    hello[12..16].copy_from_slice(b"NULL");
    stream.write_all(&hello)?;
    let mut theirs = [0u8; 64];
    stream.read_exact(&mut theirs)?;
    if theirs[0] != 0xff || theirs[9] & 1 != 1 || theirs[10] < 3 || !theirs[12..].starts_with(b"NULL\0") {
        return Err(Error::Protocol("not ZeroMQ 3 without security"));
    }

    let mut ready = b"\x05READY\x0bSocket-Type".to_vec();
    ready.extend((socket_type.len() as u32).to_be_bytes());
    ready.extend(socket_type.as_bytes());
    write_frame(stream, COMMAND, &ready)?;
    let (flags, body) = read_frame(stream)?;
    if flags & COMMAND == 0 || !body.starts_with(b"\x05READY") {
        return Err(Error::Protocol("handshake refused"));
    }
    stream.set_read_timeout(None)?;
    Ok(())
}

fn write_frame(stream: &mut TcpStream, flags: u8, body: &[u8]) -> Result<(), Error> {
    let mut frame = Vec::with_capacity(body.len() + 9);
    match u8::try_from(body.len()) {
        Ok(len) => frame.extend([flags, len]),
        Err(_) => {
            frame.push(flags | LONG);
            frame.extend((body.len() as u64).to_be_bytes());
        }
    }
    frame.extend(body);
    stream.write_all(&frame)?;
    Ok(())
}

fn read_frame(stream: &mut TcpStream) -> Result<(u8, Vec<u8>), Error> {
    /// Far more than anyone sends in one go.
    const LIMIT: u64 = 64 << 20;
    let mut flags = [0];
    stream.read_exact(&mut flags)?;
    let len = if flags[0] & LONG == 0 {
        let mut b = [0];
        stream.read_exact(&mut b)?;
        b[0] as u64
    } else {
        let mut b = [0; 8];
        stream.read_exact(&mut b)?;
        u64::from_be_bytes(b)
    };
    if len > LIMIT {
        return Err(Error::Protocol("frame too large"));
    }
    let mut body = vec![0; len as usize];
    stream.read_exact(&mut body)?;
    Ok((flags[0], body))
}

/// Requests and answers are one frame, after an empty one that ends the
/// return address.
fn write_message(stream: &mut TcpStream, body: &[u8]) -> Result<(), Error> {
    write_frame(stream, MORE, &[])?;
    write_frame(stream, 0, body)
}

fn read_message(stream: &mut TcpStream) -> Result<Vec<u8>, Error> {
    loop {
        let (flags, body) = read_frame(stream)?;
        if flags & (COMMAND | MORE) == 0 {
            return Ok(body);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A base station that sends a ramp and checks what it gets back.
    #[test]
    fn samples_arrive_in_order_both_ways() {
        let station = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = station.local_addr().unwrap();
        // Find a free port for the phone.
        let phone = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
        let sender = thread::spawn(move || {
            let (mut s, _) = station.accept().unwrap();
            handshake(&mut s, "REP").unwrap();
            let mut n = 0u32;
            while read_message(&mut s).is_ok() {
                let body: Vec<u8> =
                    (0..700).flat_map(|i| [((n + i) % 256) as f32 / 1000.0, 0.0]).flat_map(f32::to_le_bytes).collect();
                n += 700;
                if write_message(&mut s, &body).is_err() {
                    break;
                }
            }
        });

        let mut radio = SimulatedRadio::connect(address, phone).unwrap();
        let mut uplink = TcpStream::connect(phone).unwrap();
        handshake(&mut uplink, "REQ").unwrap();

        radio.transmit(SampleTime(1_500), &[Sample::new(64, -64); 100]).unwrap();
        let mut burst = [Sample::ZERO; 300];
        assert!(matches!(radio.receive(SampleTime(1_400), &mut burst), Err(Error::Overlap(_))));
        radio.receive(SampleTime(2_560), &mut burst).unwrap();
        // A ramp with 256 for its peak of 0.255.
        for (n, s) in burst.iter().enumerate() {
            let want = ((n % 256) as f32 * 256.0 / 255.0).round() as i16 * 64;
            assert_eq!(*s, Sample::new(want, 0), "{n}");
        }
        assert_eq!(radio.now(), SampleTime(2_860));
        assert!(matches!(radio.receive(SampleTime(2_000), &mut burst), Err(Error::TooLate { .. })));

        let mut sent = Vec::new();
        while sent.len() < 2_860 * 8 {
            write_message(&mut uplink, &[0]).unwrap();
            sent.extend(read_message(&mut uplink).unwrap());
        }
        assert_eq!(sent.len(), 2_860 * 8);
        for (n, s) in sent.chunks(4).enumerate() {
            let v = f32::from_le_bytes(s.try_into().unwrap());
            let sending = (1_500..1_600).contains(&(n / 2));
            let want = if !sending {
                0.0
            } else if n % 2 == 0 {
                1.0 / 512.0
            } else {
                -1.0 / 512.0
            };
            assert_eq!(v, want, "{n}");
        }
        drop(radio);
        sender.join().unwrap();
    }
}
