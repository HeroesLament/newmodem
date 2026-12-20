//! The chip's own radio, as the phone wants it: bursts at 7.68 MS/s, from a
//! recording without end, and to it while nothing is recorded.

use core::sync::atomic::{AtomicU32, Ordering};
use nrwave::ue::tally::{self, Count};

use nrwave::radio::{Radio, Sample, SampleTime};

use core::ops::Range;

use crate::play;
use crate::radio::{clock, Receiver};
use crate::stream::{self, Copier, KEPT};

use crate::config::{CENTRE_KHZ, CENTRE_MHZ};
/// The gain step that heard the cell best.
const GAIN: u8 = 78;
/// What is kept for sure, with room for a piece that is being written.
const SURE: u64 = KEPT as u64 - 4_096;
/// Samples lost when the radio is tuned: what comes meanwhile is of no use.
const SETTLING: u64 = 7_680;

/// Ticks to wait for samples: 0.2 s. Nobody asks for any that far ahead.
const PATIENCE: u64 = 3_200_000;

/// Samples that a burst has to be ahead, and for each of its own: to hand it
/// over, to stop recording and to prepare it.
const NOTICE: i64 = 4_300;
const NOTICE_EACH: (i64, i64) = (2, 1);
/// Samples that a burst may be ahead so that it is played while it is made, and
/// those that it has to be.
const UNHURRIED: i64 = 34_000;
const HURRIED: i64 = 8_800;
/// Cycles of the processor from when something is in a recording until it was
/// there at the antenna, and from when it is played until it is. In samples.
const DELAY: u64 = 0;

/// Bursts since the start, and for the first ones their length, the samples
/// there were to spare, and the slot on the radio's clock.
static BURSTS: AtomicU32 = AtomicU32::new(0);
static NOTES: [[AtomicU32; 3]; 4] = [const { [const { AtomicU32::new(0) }; 3] }; 4];
/// For bursts that are played while made: microseconds ahead when asked for;
/// how long before that the last recording of the start of a slot was asked for,
/// and was there; and how late that one came after its last sample.
static GRANTS: AtomicU32 = AtomicU32::new(0);
static GRANT_NOTES: [[AtomicU32; 4]; 4] = [const { [const { AtomicU32::new(0) }; 4] }; 4];
/// Ticks when the last short recording was asked for and was there, and its lag
/// in samples.
static HEARD: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];

fn note(length: usize, spare: i64, at: SampleTime) {
    let n = BURSTS.load(Ordering::Relaxed);
    if let Some(note) = NOTES.get(n as usize) {
        note[0].store(length as u32, Ordering::Relaxed);
        note[1].store(spare as u32, Ordering::Relaxed);
        note[2].store((at.0 / 7_680) as u32, Ordering::Relaxed);
    }
    BURSTS.store(n + 1, Ordering::Relaxed);
}

/// Tells about the bursts, and forgets them.
pub fn tell(to: &mut impl core::fmt::Write) {
    let count = BURSTS.swap(0, Ordering::Relaxed);
    let _ = write!(to, "{count} bursts (samples, spare, slot):");
    for note in &NOTES[..NOTES.len().min(count as usize)] {
        let [length, spare, slot] = note.each_ref().map(|n| n.load(Ordering::Relaxed));
        let _ = write!(to, " {length}:{}@{slot}", spare as i32);
    }
    let _ = write!(to, "\r\n");
    let count = GRANTS.swap(0, Ordering::Relaxed);
    let _ = write!(to, "{count} grants (us ahead, first symbol, all made, of that waiting for copies; -1 not sent):");
    for note in &GRANT_NOTES[..GRANT_NOTES.len().min(count as usize)] {
        let [ahead, asked, heard, lag] = note.each_ref().map(|n| n.load(Ordering::Relaxed) as i32);
        let _ = write!(to, " {ahead}:{asked}:{heard}:{lag}");
    }
    let _ = write!(to, "\r\n");
}

/// What went wrong.
#[derive(Clone, Copy, Debug)]
pub enum Trouble {
    /// It was so many samples ago that it is forgotten.
    #[allow(dead_code, reason = "shown with Debug")]
    Late(u64),
    /// No samples came for a while, after so many, when this one was needed.
    #[allow(dead_code, reason = "shown with Debug")]
    Silent(u64, u64),
    /// Two bursts are waiting already.
    Full,
}

/// The radio, with a clock that counts samples as if the crystal were right.
pub struct Own<'a, F> {
    receiver: &'a mut Receiver,
    ring: *const Sample,
    copy: Copier,
    /// How far it is tuned from the nominal frequency.
    khz: i32,
    /// A sample by its number, and its time on the clock of the phone.
    sample: u64,
    time: u64,
    /// Called now and then, for the watchdog.
    alive: F,
    /// Ticks spent on waiting for samples, and on copying them.
    pub waiting: u64,
    pub copying: u64,
    /// Most samples that the phone was behind.
    pub behind: u64,
    /// The power step it started with, which the cell's wishes count from.
    base: u32,
}

impl<'a, F: FnMut()> Own<'a, F> {
    /// Tunes the radio to `khz` above the nominal frequency and starts to
    /// record.
    ///
    /// # Safety
    /// `ring` has to be the one given to [`stream::run`].
    pub unsafe fn new(receiver: &'a mut Receiver, ring: *const Sample, khz: i32, alive: F) -> Self {
        receiver.tune(CENTRE_MHZ, CENTRE_KHZ + khz, |_| ());
        receiver.gain(Some(GAIN));
        stream::start();
        Self {
            receiver,
            ring,
            copy: Copier::with_blocks(3, 2),
            khz,
            sample: 0,
            time: KEPT as u64,
            alive,
            waiting: 0,
            copying: 0,
            behind: 0,
            base: play::step(),
        }
    }

    /// By how many millionths of a millionth the crystal is slow: that is what
    /// tuning higher makes up for.
    fn correction(&self) -> i64 {
        self.khz as i64 * 1_000_000_000 / CENTRE_MHZ as i64
    }

    /// The time of a sample. A slow crystal gives fewer samples than there
    /// should be.
    fn time(&self, sample: u64) -> SampleTime {
        let more = sample as i64 - self.sample as i64;
        // In two steps, to stay within 64 bits for weeks.
        SampleTime((self.time as i64 + more + more / 1_000 * self.correction() / 1_000_000_000) as u64)
    }

    /// The sample at a time.
    fn sample(&self, at: SampleTime) -> u64 {
        let more = at.0 as i64 - self.time as i64;
        (self.sample as i64 + more - more / 1_000 * self.correction() / 1_000_000_000).max(0) as u64
    }
}

impl<F: FnMut()> Radio for Own<'_, F> {
    type Error = Trouble;

    fn now(&self) -> SampleTime {
        // Not what is converted, but what the clock says.
        self.time(((clock() - stream::started()) * 12 / 25).max(self.sample))
    }

    fn earliest(&self) -> SampleTime {
        self.time(stream::done().saturating_sub(SURE).max(self.sample))
    }

    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Trouble> {
        (self.alive)();
        let from = self.sample(at);
        let start = clock();
        let short = burst.len() < 3_000;
        if short {
            HEARD[0].store(start as u32, Ordering::Relaxed);
        }
        self.behind = self.behind.max(stream::done().saturating_sub(from + burst.len() as u64));
        while stream::done() < from + burst.len() as u64 {
            if clock() - start > PATIENCE {
                return Err(Trouble::Silent(stream::done(), from));
            }
        }
        let there = clock();
        if short {
            HEARD[1].store(there as u32, Ordering::Relaxed);
            let now = (there - stream::started()) * 12 / 25;
            HEARD[2].store((now as i64 - (from + burst.len() as u64) as i64) as u32, Ordering::Relaxed);
        }
        // SAFETY: promised to `new`.
        let good = unsafe { stream::copy(self.ring, from, burst) };
        self.waiting += there - start;
        self.copying += clock() - there;
        if good && from >= self.sample {
            Ok(())
        } else {
            Err(Trouble::Late(stream::done() - from))
        }
    }

    fn power(&mut self, decibels: i16) -> Option<i8> {
        /// What a step is worth, in tenths of a decibel: measured at a cell.
        const STEP: i32 = 36;
        let top = crate::radio::POWER_STEPS as i32 - 1;
        if self.base > top as u32 {
            // Silent: there is nothing to turn up.
            return None;
        }
        /// Whether the cell's wishes are followed. Not yet: the cell judges by
        /// the blocks it reads best, and asks for less until nothing is left.
        const FOLLOW: bool = false;
        let wanted = self.base as i32 + (decibels as i32 * 10 + STEP / 2).div_euclid(STEP);
        // Left as it is while the wishes are not followed: something else
        // may be choosing the step.
        let step = if FOLLOW { wanted.clamp(0, top) } else { (play::step() as i32).clamp(0, top) };
        if step as u32 != play::step() {
            play::set_step(step as u32);
        }
        Some(((top - step) * STEP / 10) as i8)
    }

    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Trouble> {
        (self.alive)();
        let from = self.sample(at) - DELAY;
        let now = (clock() - stream::started()) * 12 / 25;
        let ahead = from as i64 - now as i64;
        let spare = ahead - NOTICE - burst.len() as i64 * NOTICE_EACH.0 / NOTICE_EACH.1;
        note(burst.len(), spare, at);
        tally::spare(spare);
        if spare < 0 {
            // As if the cell had not heard it, which it can deal with.
            tally::count(Count::SentLate);
            return Ok(());
        }
        // SAFETY: promised to `new`.
        if unsafe { play::send(self.ring, &mut self.copy, from, burst) } {
            tally::count(Count::Sent);
            Ok(())
        } else {
            tally::count(Count::Full);
            Err(Trouble::Full)
        }
    }

    fn transmit_as_made(
        &mut self,
        at: SampleTime,
        slot: &mut [Sample],
        range: Range<usize>,
        make: &mut dyn FnMut(&mut [Sample], &dyn Fn(usize)) -> bool,
    ) -> Result<(), Trouble> {
        (self.alive)();
        let from = self.sample(at) - DELAY;
        let now = (clock() - stream::started()) * 12 / 25;
        let ahead = from as i64 - now as i64;
        if ahead > UNHURRIED {
            return if make(slot, &|_| ()) { self.transmit(at, &slot[range]) } else { Ok(()) };
        }
        note(range.len(), ahead - HURRIED, at);
        let n = GRANTS.load(Ordering::Relaxed);
        if let Some(g) = GRANT_NOTES.get(n as usize) {
            let t = clock() as u32;
            g[0].store((ahead * 1_000 / 7_680) as u32, Ordering::Relaxed);
            g[1].store(t.wrapping_sub(HEARD[0].load(Ordering::Relaxed)) / 16, Ordering::Relaxed);
            g[2].store(t.wrapping_sub(HEARD[1].load(Ordering::Relaxed)) / 16, Ordering::Relaxed);
            g[3].store(u32::MAX, Ordering::Relaxed);
        }
        GRANTS.store(n + 1, Ordering::Relaxed);
        // SAFETY: promised to `new`.
        let order = if ahead < HURRIED { None } else { unsafe { play::send_as_made(self.ring, from, range.clone()) } };
        tally::spare(ahead - HURRIED);
        let Some((order, room)) = order else {
            tally::count(if ahead < HURRIED { Count::MadeLate } else { Count::Full });
            return Ok(());
        };
        tally::count(Count::Made);
        // Made here, where memory is fast, and copied symbol by symbol to
        // where it can stay until it has been played: at two bytes a sample,
        // as the copying is what takes the time.
        let (first, to) = (slot.as_mut_ptr(), room.as_mut_ptr().cast::<u8>());
        let copy = core::cell::RefCell::new(&mut self.copy);
        let copied = core::cell::Cell::new(range.start / 32 * 32);
        let scale = core::cell::Cell::new(0i16);
        let told = core::cell::Cell::new(false);
        let start = clock();
        let first_at = core::cell::Cell::new(0u32);
        let waited = core::cell::Cell::new(0u32);
        make(slot, &|done| {
            if done <= range.start {
                return;
            }
            if first_at.get() == 0 {
                first_at.set((clock() - start) as u32 / 16);
            }
            let mut copy = copy.borrow_mut();
            let before = clock();
            copy.finish();
            waited.set(waited.get() + (clock() - before) as u32);
            if told.replace(true) {
                play::more(order, copied.get().clamp(range.start, range.end) - range.start);
            } else {
                // SAFETY: these samples have been written, and nobody writes
                // them again.
                scale.set(play::scale(unsafe {
                    core::slice::from_raw_parts(first.add(range.start), done - range.start)
                }));
            }
            let from = copied.get();
            let until = if done >= range.end { range.end.next_multiple_of(32) } else { done / 32 * 32 };
            if until > from {
                // SAFETY: within a slot, whose samples up to here are not
                // written or read again by who makes them. They become half as
                // many bytes where they are, and go to as many of the room.
                unsafe {
                    nrwave::phy::upsample::narrow(
                        core::slice::from_raw_parts_mut(first.add(from), until - from),
                        scale.get(),
                    );
                    copy.start(first.add(from), to.add(2 * from).cast(), (until - from) * 2);
                }
                copied.set(until);
            }
        });
        copy.borrow_mut().finish();
        play::more(order, range.len());
        if let Some(g) = GRANT_NOTES.get(n as usize) {
            g[1].store(first_at.get(), Ordering::Relaxed);
            g[2].store((clock() - start) as u32 / 16, Ordering::Relaxed);
            g[3].store(waited.get() / 16, Ordering::Relaxed);
        }
        Ok(())
    }

    fn tune(&mut self, offset_hz: i32) -> Result<bool, Trouble> {
        (self.alive)();
        let khz = (offset_hz + 500).div_euclid(1_000);
        if khz == self.khz {
            return Ok(true);
        }
        // The other processor turns the radio round for what is to be sent.
        while !play::idle() {}
        self.receiver.tune(CENTRE_MHZ, CENTRE_KHZ + khz, |_| ());
        self.receiver.gain(Some(GAIN));
        // The clock goes on from here at another pace.
        let sample = stream::done() + SETTLING;
        self.time = self.time(sample).0;
        self.sample = sample;
        self.khz = khz;
        Ok(true)
    }

    fn offset_hz(&self) -> i32 {
        self.khz * 1_000
    }
}

impl<F> Drop for Own<'_, F> {
    fn drop(&mut self) {
        stream::stop();
    }
}
