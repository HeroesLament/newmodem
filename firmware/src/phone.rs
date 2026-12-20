//! The phone, with its own radio or with one that is lent to it.

use core::fmt::{self, Write};

#[cfg(feature = "iron5g-air")]
use iron5g_interop::air::AirNas as BoardNas;
use nrwave::phone::{self, Camped, Carrier, Phone};
#[cfg(not(feature = "iron5g-air"))]
use nrwave::stack::nas::Nas as BoardNas;
pub type Memory = phone::Memory<BoardNas>;
use nrwave::phy::{SAMPLE_RATE_HZ, SLOT};
use nrwave::radio::{Radio, Sample, SampleTime};
use nrwave::remote::{self, Error, RemoteRadio};
use nrwave::stack::nas::Sim;
use nrwave::ue::trial::{self, News};

use crate::own::{self, Own, Trouble};
use crate::play;
use crate::radio::{clock, peek, Receiver};
use crate::stream;
use crate::usb::{Silence, Usb};

const CARRIER: Carrier = Carrier { centre_hz: 2_489_000_000, ssb_offset: -10 };
/// Where this board has to tune to hear the cell. Only a first guess.
const CRYSTAL_KHZ: i32 = -8;
/// Ticks of the [`clock`] in a millisecond.
const MS: u64 = 16_000;

/// Finds the cell with the chip's own radio and reads its SIB1, `rounds` times
/// from the start.
///
/// # Safety
/// `ring` has to be the one given to [`stream::run`].
#[inline(never)]
pub unsafe fn camp(
    receiver: &mut Receiver,
    ring: *const Sample,
    memory: &mut Memory,
    rounds: u8,
    mut alive: impl FnMut(),
) {
    // SAFETY: promised to this function.
    let radio = unsafe { Own::new(receiver, ring, CRYSTAL_KHZ, &mut alive) };
    let mut phone = Phone::new(radio, memory, CARRIER);
    let (mut heard, mut slowest, mut all) = (0, 0, 0);
    for round in 1..=rounds {
        let radio = phone.radio();
        (radio.waiting, radio.copying, radio.behind) = (0, 0, 0);
        let start = clock();
        let result = phone.camp();
        let took = (clock() - start) / MS;
        let (slowest_piece, missed, steps) = stream::load();
        let _ = write!(Usb, "{round:2}: {took:5} ms, pieces {slowest_piece}/3200, {missed} late, {steps:?}, ");
        match result {
            Ok(mut camped) => {
                heard += 1;
                all += took;
                slowest = slowest.max(took);
                let radio = camped.radio();
                let (waiting, copying, behind, tuned) = (radio.waiting, radio.copying, radio.behind, radio.offset_hz());
                let (cell, sib1) = (camped.cell(), camped.sib1());
                let _ = write!(
                    Usb,
                    "cell {}, frame {}, tuned {} kHz, {} Hz off, network {}, gNB {} (waited {} ms, copied {} ms, behind {} us)\r\n",
                    cell.pci.get(),
                    cell.broadcast.frame,
                    tuned / 1_000,
                    cell.frequency_offset_hz,
                    sib1.plmn,
                    sib1.cell >> 14,
                    waiting / MS,
                    copying / MS,
                    behind * 1_000 / 7_680,
                );
                if round == 1 {
                    stay(&mut camped);
                }
            }
            Err(e) => _ = write!(Usb, "{e:?}\r\n"),
        }
    }
    let _ = write!(Usb, "{} bytes of stack left\r\n", crate::stack_left());
    let _ = write!(
        Usb,
        "camped {heard} of {rounds} times, after {} ms, {slowest} at worst\r\nEND\r\n",
        all.checked_div(heard).unwrap_or(0)
    );
}

/// Power step of the transmitter to start with, 0 to 7. The cell asks for
/// more or less from there.
const POWER: u32 = 7;

/// Registers and pings over the air. The PC at the other end of the USB port
/// has the SIM card: `newmodem board PORT SIM ADDRESS`.
///
/// # Safety
/// `ring` has to be the one given to [`stream::run`].
#[inline(never)]
pub unsafe fn register(receiver: &mut Receiver, ring: *const Sample, memory: &mut Memory, mut alive: impl FnMut()) {
    match remote::ask_for_card(&mut Usb) {
        Ok(Some((sim, there))) => {
            play::set_step(POWER);
            // SAFETY: promised to this function.
            let radio = unsafe { Own::new(receiver, ring, CRYSTAL_KHZ, &mut alive) };
            if let Err(e) = on_air(radio, memory, sim, there) {
                let _ = write!(Usb, "not connected: {e:?}\r\n");
            }
            play::set_step(play::SILENT);
            let _ = write!(Usb, "{:?}, {:?}\r\n", play::report(), stream::load());
            own::tell(&mut Usb);
        }
        _ => _ = write!(Usb, "no SIM card\r\n"),
    }
    let _ = write!(Usb, "transmitter off, {} bytes of stack left\r\nEND\r\n", crate::stack_left());
}

/// Stays and pings for [`STAY`] slots instead of five pings.
pub static LONG: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
const STAY: u64 = 14_000;

/// The SIM card that the firmware was built with, if any: identity, key and
/// operator's key as in the file for `newmodem ping`, in NEWMODEM_SIM. With it
/// the board goes on the air by itself, see [`walk`].
const CARD: Option<&str> = option_env!("NEWMODEM_SIM");
/// Whom it pings then: the network's own end of the session.
const THERE: [u8; 4] = [10, 45, 0, 1];

/// The card the firmware was built with.
fn card() -> Option<Sim> {
    let mut parts = CARD?.split_whitespace();
    let identity = parts.next()?;
    let mut key = || Some(u128::from_str_radix(parts.next()?, 16).ok()?.to_be_bytes());
    Sim::new(identity, key()?, key()?)
}

/// True if the firmware can go on the air by itself.
pub fn has_card() -> bool {
    card().is_some()
}

/// Registers with the card the firmware was built with, stays and pings, and
/// starts again whenever the connection is lost, for ever. For a board on a
/// battery, with nobody at the USB port: what it says there is for whoever
/// listens anyway.
///
/// # Safety
/// `ring` has to be the one given to [`stream::run`].
#[inline(never)]
pub unsafe fn walk(receiver: &mut Receiver, ring: *const Sample, memory: &mut Memory, mut alive: impl FnMut()) -> ! {
    let Some(sim) = card() else { loop {} };
    WALKING.store(true, core::sync::atomic::Ordering::Relaxed);
    nrwave::ue::tally::clock(|| (clock() - stream::started()) * 12 / 25);
    play::set_step(POWER);
    // One radio and one phone for good, as for the tries of an order: the
    // radio is started once, and every new try begins with a search.
    // SAFETY: promised to this function.
    let radio = unsafe { Own::new(receiver, ring, CRYSTAL_KHZ, &mut alive) };
    let mut phone = Phone::new(radio, memory, CARRIER);
    loop {
        // On a battery nothing is said; plugged in again, it is.
        crate::usb::look_for_host();
        match once(&mut phone, sim.clone(), THERE) {
            Ok(_) => {}
            Err(e) => _ = write!(Usb, "lost: {e:?}\r\n"),
        }
    }
}

/// One line of everything counted so far, for whoever reads the port: names
/// and numbers, as `ORACLE name=number ...`. See [`nrwave::ue::tally`].
fn oracle(time: u64, ping: u16, took: u64) {
    use nrwave::ue::tally;
    let (counts, tightest) = tally::read();
    let step = play::step();
    let _ = write!(Usb, "ORACLE ms={time} ping={ping} took_ms={took} step={step}");
    for (name, count) in tally::NAMES.iter().zip(counts) {
        let _ = write!(Usb, " {name}={count}");
    }
    // In microseconds, at 7.68 samples each.
    let (latest, advance, asked) = tally::gauges();
    let us = |samples: i32| samples as i64 * 1_000 / 7_680;
    let _ = write!(Usb, " tightest_us={} latest_us={} advance={advance} asked={asked}", us(tightest), us(latest));
    for (name, samples) in ["hear", "fetch", "due", "say", "rest", "read"].iter().zip(tally::steps()) {
        let _ = write!(Usb, " {name}_us={}", us(samples as i32));
    }
    let _ = write!(Usb, " tpc={:?} ldpc={:?}", tally::commands(), tally::decoded());
    // Cell levels for event A3, in dB on the receiver's scale.
    let (serving, neighbour, reports) = tally::measurements();
    let db = |q: i32| q as f32 / 4.0;
    match (serving, neighbour) {
        (Some(s), Some((pci, n))) => {
            _ = write!(Usb, " meas=serving:{:.1},pci{pci}:{:.1},diff:{:.1}", db(s), db(n), db(n - s))
        }
        (Some(s), None) => _ = write!(Usb, " meas=serving:{:.1}", db(s)),
        _ => {}
    }
    let _ = write!(Usb, " reports={reports}");
    let (serving, neighbour, lead) = tally::raw_ranges();
    if let Some((lo, hi)) = serving {
        let _ = write!(Usb, " raw_s={:.1}..{:.1}", db(lo), db(hi));
    }
    if let Some((lo, hi)) = neighbour {
        let _ = write!(Usb, " raw_n={:.1}..{:.1}", db(lo), db(hi));
    }
    if let Some(lead) = lead {
        let _ = write!(Usb, " lead={:.1}", db(lead));
    }
    // Slots with nothing for the phone, with a permission and with a block:
    // how many, and what each step took on average.
    for (name, (count, means)) in ["idle", "grant", "block"].iter().zip(tally::kinds()) {
        let _ = write!(Usb, " {name}={count}");
        for mean in means {
            let _ = write!(Usb, "/{}", us(mean as i32));
        }
    }
    let _ = write!(Usb, "\r\n");
    // What led to an answer that was too late, once it has been caught.
    let mut first = true;
    tally::dump(|what, number, time| {
        let _ = write!(Usb, "{}{}{number}@{time}", if first { "TRACE " } else { " " }, what as char);
        first = false;
    });
    if !first {
        let _ = write!(Usb, "\r\n");
    }
}

/// Goes through the power steps while connected, for measuring them.
const SWEEP: bool = false;
/// Stays for ever, with a ping every [`WALK_PAUSE`] slots.
static WALKING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
const WALK_PAUSE: u64 = 100;

/// Calls that are made before giving up.
const TRIES: u32 = 4;

#[inline(never)]
fn on_air<F: FnMut()>(
    radio: Own<'_, F>,
    memory: &mut Memory,
    sim: Sim,
    there: [u8; 4],
) -> Result<(), phone::Error<Trouble>> {
    let mut phone = Phone::new(radio, memory, CARRIER);
    let mut last = Ok(());
    for attempt in 1..=TRIES {
        match once(&mut phone, sim.clone(), there) {
            Ok(true) => return Ok(()),
            Ok(false) => last = Ok(()),
            Err(e) => {
                let _ = write!(Usb, "try {attempt}: {e:?}\r\n");
                last = Err(e);
            }
        }
    }
    last
}

/// Finds the cell, registers and pings. True if any ping came back.
#[inline(never)]
fn once<F: FnMut()>(
    phone: &mut Phone<'_, Own<'_, F>, BoardNas>,
    sim: Sim,
    there: [u8; 4],
) -> Result<bool, phone::Error<Trouble>> {
    let camped = phone.camp()?;
    let sib1 = camped.sib1();
    let _ = write!(Usb, "cell {}, network {}, gNB {}\r\n", camped.cell().pci.get(), sib1.plmn, sib1.cell >> 14);
    let identity = (peek(0x6003_507c) as u64) << 32 | clock() & 0xffff_ffff;
    let mut connected = camped.connect(sim, identity)?;
    let _ = write!(Usb, "CONNECTED as {:#06x}\r\n", connected.cell_address());
    let walking = WALKING.load(core::sync::atomic::Ordering::Relaxed);
    let mut last = (0, 0);
    let mut tell = |time: u64, news: News| match news {
        // On its own it says what it counted every five seconds, in one
        // line, and not every ping: writing takes time that the phone needs.
        News::Back(i, took) if walking => last = (i, took),
        News::Tick => {
            oracle(time, last.0, last.1);
            // To find out what each power step is worth: the next one every
            // ten seconds, from the weakest up, and round again.
            if SWEEP {
                let step = (time as u32 / 10_000) % crate::radio::POWER_STEPS;
                play::set_step(step);
            }
        }
        News::Back(i, took) => _ = write!(Usb, "  {time} ms: PING {i} CAME BACK after {took} ms\r\n"),
        News::Event(event) => _ = write!(Usb, "  {time} ms: {event:?}\r\n"),
    };
    let back = if WALKING.load(core::sync::atomic::Ordering::Relaxed) {
        trial::stay(&mut connected, there, u64::MAX, WALK_PAUSE, &mut tell)?.1
    } else if LONG.load(core::sync::atomic::Ordering::Relaxed) {
        // Long enough to be sent to another cell meanwhile.
        let (sent, back) = trial::stay(&mut connected, there, STAY, 250, &mut tell)?;
        let _ = write!(
            Usb,
            "{back} of {sent} pings came back, at the end as {:#06x} in cell {}\r\n",
            connected.cell_address(),
            connected.cell().pci.get()
        );
        back
    } else {
        let back = trial::run(&mut connected, there, 4_000, &mut tell)?;
        let _ = write!(Usb, "{back} of {} pings came back\r\n", trial::PINGS);
        back
    };
    for (what, (count, spent)) in ["nothing", "a permission", "a block"].iter().zip(connected.spent()) {
        let each = spent.map(|s| s as u64 * 1_000 / 7_680 / count.max(1) as u64);
        let _ = write!(
            Usb,
            "{count} slots with {what}, us each (hear, fetch, due, say, of it fill, rest, read): {each:?}\r\n"
        );
    }
    connected.linger(10)?;
    Ok(back > 0)
}

/// Sends `count` bursts of 1 ms that sweep through the channel, one every 10 ms,
/// at a power `step`; or plays them with the transmitter off if there is no such
/// step. For trying out the transmitter.
///
/// # Safety
/// `ring` has to be the one given to [`stream::run`].
#[inline(never)]
pub unsafe fn beacon(receiver: &mut Receiver, ring: *const Sample, step: u8, count: u8, mut alive: impl FnMut()) {
    #[repr(align(16))]
    struct Burst([Sample; SLOT]);
    let burst = &mut Burst([Sample::ZERO; SLOT]).0[..];
    // As short as an answer, if asked to.
    let kind = step >> 4;
    let (burst, step) = if kind == 1 { (&mut burst[..1_096], step & 15) } else { (burst, step) };
    let step = if kind == 2 { step & 15 } else { step };
    let on = (step as u32) < crate::radio::POWER_STEPS;
    play::set_step(if on { step as u32 } else { play::SILENT });
    // SAFETY: promised to this function.
    let mut radio = unsafe { Own::new(receiver, ring, CRYSTAL_KHZ, &mut alive) };
    let burst = if kind == 2 {
        use nrwave::phy::{grid::Tuning, pucch, uplink::Modulator};
        let place = pucch::Place::common(1, 0, nrwave::phy::Pci::new(1).expect("small"), None, 25).expect("set 1");
        let mut modulator = Modulator::new(burst, Tuning::new(2_489_000_000, 0));
        place.write(7, pucch::Report { answers: &[true], request: false }, &mut modulator);
        &mut burst[SLOT - 1_096..]
    } else {
        sweep(burst);
        burst
    };
    let mut at = radio.now() + 8 * 7_680;
    for _ in 0..count {
        if let Err(e) = radio.transmit(at, burst) {
            let _ = write!(Usb, "{e:?}\r\n");
        }
        at = at + 76_800;
        while radio.now() + 8 * 7_680 < at {}
    }
    while !play::idle() {}
    let heard = radio.receive(radio.now(), &mut burst[..512]).is_ok();
    drop(radio);
    play::set_step(play::SILENT);
    let _ = write!(Usb, "{:?}, {:?}, hears {heard}, transmitter off\r\nEND\r\n", play::report(), stream::load());
}

/// A sweep from -2 to 2 MHz. Phases are in 1/65,536 of a turn.
fn sweep(burst: &mut [Sample]) {
    let len = burst.len() as i64;
    for (n, s) in burst.iter_mut().enumerate() {
        // Frequency goes from -f to f, with f = 25/96 of the rate.
        let n = n as i64;
        let phase = (n * n - n * len) * 65_536 * 25 / (96 * len);
        *s = nrwave::phy::fft::root((phase >> 7) as i32);
    }
}

/// Stays on the cell for some time, and tells how well that goes.
fn stay<F: FnMut()>(camped: &mut Camped<'_, Own<'_, F>, BoardNas>) {
    const SLOTS: u32 = 2_000;
    let _ = stream::load();
    let radio = camped.radio();
    (radio.waiting, radio.copying, radio.behind) = (0, 0, 0);
    let start = clock();
    let mut heard = 0;
    for _ in 0..SLOTS {
        match camped.slot() {
            Ok(came) => heard += came as u32,
            Err(e) => {
                let _ = write!(Usb, "    {e:?}\r\n");
                return;
            }
        }
    }
    let took = clock() - start;
    let (slowest, late, steps) = stream::load();
    let radio = camped.radio();
    let _ = write!(
        Usb,
        "    stayed {SLOTS} slots, SIB1 {heard} times, pieces {slowest}/3200, {late} late, {steps:?}; {} ms: waited {}, copied {}, behind {} us\r\n",
        took / MS,
        radio.waiting / MS,
        radio.copying / MS,
        radio.behind * 1_000 / 7_680,
    );
}

/// Registers and pings with a radio at the other end of the USB port: run
/// `newmodem board PORT COMMAND...` on the PC, where COMMAND starts
/// `newmodem lend` next to the base station.
///
/// The base station waits for the phone, so samples may take their time on the
/// way. The program works out what a real clock would have said.
#[inline(never)]
pub fn borrow(memory: &mut Memory) {
    let radio = match RemoteRadio::connect(Usb) {
        Ok(radio) => Timed::new(radio),
        Err(Silence) => return,
    };
    match call(radio, memory) {
        Ok(()) => {}
        Err(phone::Error::Radio(Error::Line(Silence))) => _ = write!(Usb, "the radio went away\r\n"),
        Err(phone::Error::Radio(Error::Refused(at))) => _ = write!(Usb, "the radio refused a burst at {}\r\n", at.0),
        Err(other) => _ = write!(Usb, "not connected: {other:?}\r\n"),
    }
}

#[inline(never)]
fn call(mut radio: Timed, memory: &mut Memory) -> Result<(), phone::Error<Error<Silence>>> {
    let Some((sim, there)) = remote::ask_for_card(radio.radio.line()).map_err(Error::Line)? else {
        let _ = write!(Usb, "no SIM card\r\n");
        return Ok(());
    };
    let mut phone = Phone::new(radio, memory, CARRIER);

    phone.radio().start("cell search and SIB1");
    let mut camped = phone.camp()?;
    camped.radio().finish();
    let sib1 = camped.sib1();
    let _ = write!(Usb, "cell {}, network {}, gNB {}\r\n", camped.cell().pci.get(), sib1.plmn, sib1.cell >> 14);

    // The chip's noise source.
    let identity = (peek(0x6003_507c) as u64) << 32 | clock() & 0xffff_ffff;
    camped.radio().start("call");
    let mut connected = camped.connect(sim, identity)?;
    connected.radio().finish();
    let _ = write!(Usb, "CONNECTED\r\n");
    connected.radio().start("session");
    let back = trial::run(&mut connected, there, 5_000, &mut |time, news| match news {
        News::Back(i, took) => _ = write!(Usb, "  {time} ms: PING {i} CAME BACK after {took} ms\r\n"),
        News::Event(event) => _ = write!(Usb, "  {time} ms: {event:?}\r\n"),
        News::Tick => {}
    })?;
    connected.radio().finish();
    let _ = write!(Usb, "{back} of {} pings came back, {} bytes of stack left\r\n", trial::PINGS, crate::stack_left());
    connected.linger(10)
}

/// A radio that works out whether the phone would be in time if samples came
/// by the clock. It takes for granted that recording goes on while the phone
/// computes: a slot that comes while the last one is still being worked on has
/// to wait in memory. Waiting for the line does not count. Times are in ticks.
struct Timed {
    radio: RemoteRadio<Usb>,
    /// When computing went on after the last burst.
    since: u64,
    /// When the processor is done with everything so far, on the cell's clock.
    free: Option<u64>,
    computed: u64,
    /// Longest computing in one go, and in which slot.
    longest: (u64, u64),
    /// Bursts that were ready too late to be sent.
    late: u32,
    /// Least time left before a burst had to leave.
    spare: i64,
    /// Longest wait of a finished recording.
    waited: i64,
    name: &'static str,
}

/// Ticks as milliseconds.
struct Ms(i64);

impl fmt::Display for Ms {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let hundredths = self.0 / (MS as i64 / 100);
        let sign = if hundredths < 0 { "-" } else { "" };
        let size = hundredths.unsigned_abs();
        write!(f, "{sign}{}.{:02} ms", size / 100, size % 100)
    }
}

impl Timed {
    fn new(radio: RemoteRadio<Usb>) -> Self {
        Self { radio, since: clock(), free: None, computed: 0, longest: (0, 0), late: 0, spare: 0, waited: 0, name: "" }
    }

    fn start(&mut self, name: &'static str) {
        (self.free, self.computed, self.late, self.waited, self.name) = (None, 0, 0, 0, name);
        self.spare = i64::MAX;
        self.longest = (0, 0);
        self.since = clock();
    }

    fn finish(&mut self) {
        let ms = |ticks| Ms(ticks);
        let _ = write!(
            Usb,
            "  {}: computed {}, recordings waited up to {}",
            self.name,
            ms(self.computed as i64),
            ms(self.waited)
        );
        if self.spare < i64::MAX {
            let _ = write!(Usb, ", {} bursts late, time to spare {}", self.late, ms(self.spare));
        }
        let _ = write!(Usb, ", longest {} in slot {}\r\n", ms(self.longest.0 as i64), self.longest.1);
    }

    /// Ticks at a point of the cell's clock.
    fn ticks(at: SampleTime) -> u64 {
        at.0 * (MS * 1_000) / SAMPLE_RATE_HZ as u64
    }

    fn compute(&mut self) {
        let spent = clock() - self.since;
        self.computed += spent;
        if spent > self.longest.0 {
            self.longest = (spent, self.radio.now().0 / 7_680);
        }
        if let Some(free) = &mut self.free {
            *free += spent;
        }
    }
}

impl Radio for Timed {
    type Error = Error<Silence>;

    fn now(&self) -> SampleTime {
        self.radio.now()
    }

    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Self::Error> {
        self.compute();
        let result = self.radio.receive(at, burst);
        let complete = Self::ticks(at + burst.len() as u64);
        let free = self.free.unwrap_or(0);
        self.waited = self.waited.max(free as i64 - complete as i64);
        self.free = Some(free.max(complete));
        self.since = clock();
        result
    }

    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Self::Error> {
        self.compute();
        if let Some(free) = self.free {
            let spare = Self::ticks(at) as i64 - free as i64;
            self.late += (spare < 0) as u32;
            self.spare = self.spare.min(spare);
        }
        let result = self.radio.transmit(at, burst);
        self.since = clock();
        result
    }
}
