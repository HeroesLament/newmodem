//! Plays bursts at a given moment. The engine that records has a twin for the
//! other way, which reads its samples from the same banks of memory at 40 MHz.
//! A bank lasts 0.4 ms, so the next one is filled while one is played. The
//! engine cannot count further than a bank, and has to be started again for the
//! next one, which leaves a hole of 0.6 us.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use nrwave::phy::upsample::{self, BEFORE, GROUP};
use nrwave::phy::SLOT;
use nrwave::radio::Sample;

use crate::radio::{self, poke};
use crate::stream::{cycles, wait, Copier, Moment, BANKS, BLOCK, KEPT, ROUND};

/// Its control register, like that of the one that records.
const CONTROL: usize = 0x6003_3d64;
/// Cycles for a sample that is played: 40 MHz.
const CYCLES: u32 = 6;
/// Cycles for a sample of a burst are 125/4.
const BURST_CYCLES: (i64, i64) = (125, 4);

/// Cycles before a burst that recording has to stop, and for each group of it.
/// The first bank has to be filled by then, and half of the second one.
const PREPARE: u32 = 40_000;
const PREPARE_GROUP: u32 = 25;
/// Cycles that the amplifiers get to turn round.
pub const TURN: u32 = 2_400;

/// Samples that are kept ready in internal memory, and what they become.
const CHUNK: usize = 384;
const CHUNK_GROUPS: usize = 500;
const _: () = assert!(upsample::used(CHUNK_GROUPS) == CHUNK);
/// Samples of the chunk before that a chunk needs.
const TAIL: usize = 8;
/// Where the burst starts in what the chunks are cut from, so that the first
/// one with its tail has what the filter needs.
const START: usize = TAIL - (upsample::REACH - BEFORE);
const _: () = assert!(START >= BEFORE);

/// Samples that an order takes, with room for the filter, in whole chunks.
const ROOM: usize = 8_192;
const _: () = assert!(SLOT < ROOM);
/// Orders that can wait.
const ORDERS: usize = 4;
/// Samples of external memory after the ring that are used.
pub const OUTSIDE: usize = ORDERS * ROOM;

/// Groups in a bank.
const GROUPS: usize = ROUND / GROUP;
/// Samples at its end that are left out while the engine is started again.
const HOLE: usize = 24;
/// Groups of the second bank that are filled before the first one is played.
const AHEAD: usize = GROUPS / 4;
/// Groups of silence after a burst.
const SILENCE: usize = 64;
/// Cycles before the next start that the last bank is taken away.
const AWAY: u32 = 70;

/// A burst that waits to be sent.
struct Order {
    full: AtomicBool,
    /// Number of its first sample, and how many there are.
    at: Moment,
    len: AtomicU32,
    /// For [`upsample::amplify`].
    gain: AtomicU32,
    /// Where it is, and how many of its samples are there already.
    from: AtomicU32,
    there: AtomicU32,
    /// Two bytes a sample, as [`upsample::narrow`] leaves them.
    narrow: AtomicBool,
}

static QUEUE: [Order; ORDERS] = [const {
    Order {
        full: AtomicBool::new(false),
        at: Moment::new(),
        len: AtomicU32::new(0),
        gain: AtomicU32::new(0),
        from: AtomicU32::new(0),
        there: AtomicU32::new(0),
        narrow: AtomicBool::new(false),
    }
}; ORDERS];
/// Number of the next order in, and out.
static IN: AtomicU32 = AtomicU32::new(0);
static OUT: AtomicU32 = AtomicU32::new(0);

/// The power step, or [`SILENT`].
static STEP: AtomicU32 = AtomicU32::new(SILENT);
/// Plays everything, but with the transmitter off.
pub const SILENT: u32 = u32::MAX;

/// Bursts played, those that came too late, and for the last one the cycles that
/// were left before it, and before its second and third bank.
static PLAYED: AtomicU32 = AtomicU32::new(0);
static LATE: AtomicU32 = AtomicU32::new(0);
static LEFT: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
/// Fewest cycles left before any burst.
static LEAST: AtomicU32 = AtomicU32::new(i32::MAX as u32);
/// Cycles that turning to the transmitter took, and back.
static TURNS: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
/// Cycles that the phone spent on handing over the last burst.
static HANDED: AtomicU32 = AtomicU32::new(0);
/// Cycles that filling the first bank took.
static FILLED: AtomicU32 = AtomicU32::new(0);

/// What [`PLAYED`] and the others say: played, late, cycles left, turns,
/// and cycles for handing it over and for the first bank.
pub fn report() -> (u32, u32, [i32; 3], [u32; 2], u32, u32, i32) {
    let get = |a: &AtomicU32| a.load(Ordering::Relaxed);
    (
        get(&PLAYED),
        get(&LATE),
        LEFT.each_ref().map(|l| get(l) as i32),
        TURNS.each_ref().map(get),
        get(&HANDED),
        get(&FILLED),
        LEAST.swap(i32::MAX as u32, Ordering::Relaxed) as i32,
    )
}

/// Chooses the power step, or [`SILENT`]. The radio has to be up.
pub fn set_step(step: u32) {
    if step != SILENT {
        radio::choose_power(step);
    }
    STEP.store(step, Ordering::Relaxed);
}

/// The power step chosen, or [`SILENT`].
pub fn step() -> u32 {
    STEP.load(Ordering::Relaxed)
}

/// Drops what waits. Only while nothing is recorded.
pub fn forget() {
    QUEUE.iter().for_each(|o| o.full.store(false, Ordering::Relaxed));
    IN.store(0, Ordering::Relaxed);
    OUT.store(0, Ordering::Release);
}

/// True if nothing waits to be sent.
pub fn idle() -> bool {
    QUEUE.iter().all(|o| !o.full.load(Ordering::Acquire))
}

/// Has a burst sent whose first sample is number `at`, as loud as it goes
/// without being cut off. Only for the processor of the phone, which has to find
/// out by [`report`] if it was too late. `copy` is its own. False if too many
/// wait already.
///
/// # Safety
/// `ring` has to be the one given to [`run`](crate::stream::run).
pub unsafe fn send(ring: *const Sample, copy: &mut Copier, at: u64, burst: &[Sample]) -> bool {
    assert!(burst.len() <= SLOT);
    let start = cycles();
    let number = IN.load(Ordering::Relaxed);
    let i = number as usize % ORDERS;
    let order = &QUEUE[i];
    if order.full.load(Ordering::Acquire) {
        return false;
    }
    let bytes = size_of_val(burst).next_multiple_of(2 * BLOCK);
    // SAFETY: this part of the external memory is for this order only, and the
    // other processor does not look at it until it is full. Some samples after
    // the burst may be copied too, which are memory as well, and not used.
    let to = unsafe { ring.cast_mut().add(KEPT + i * ROOM) };
    // SAFETY: as above.
    unsafe { copy.start(burst.as_ptr(), to, bytes) };
    order.gain.store(upsample::gain(burst) as u32, Ordering::Relaxed);
    copy.finish();
    order.from.store(to as u32, Ordering::Relaxed);
    order.narrow.store(false, Ordering::Relaxed);
    order.there.store(burst.len() as u32, Ordering::Relaxed);
    order.at.store(at);
    order.len.store(burst.len() as u32, Ordering::Relaxed);
    order.full.store(true, Ordering::Release);
    IN.store(number + 1, Ordering::Relaxed);
    HANDED.store(cycles().wrapping_sub(start), Ordering::Relaxed);
    true
}

/// Has a burst sent that is still to be made: `range` of a slot, the first
/// sample of which is number `at`. Returns what to tell [`more`], and where the
/// slot goes as it is made: its samples brought down to two bytes each by
/// [`upsample::narrow`], in external memory, which is free until the burst has
/// been played. `None` if too many wait already.
///
/// # Safety
/// `ring` has to be the one given to [`run`](crate::stream::run).
pub unsafe fn send_as_made(
    ring: *const Sample,
    at: u64,
    range: core::ops::Range<usize>,
) -> Option<(usize, &'static mut [Sample])> {
    let number = IN.load(Ordering::Relaxed);
    let i = number as usize % ORDERS;
    let order = &QUEUE[i];
    if order.full.load(Ordering::Acquire) {
        return None;
    }
    // SAFETY: this part of the external memory is for this order only.
    let room = unsafe { core::slice::from_raw_parts_mut(ring.cast_mut().add(KEPT + i * ROOM), SLOT) };
    order.from.store(room.as_ptr() as u32 + 2 * range.start as u32, Ordering::Relaxed);
    order.narrow.store(true, Ordering::Relaxed);
    order.there.store(0, Ordering::Relaxed);
    order.at.store(at);
    order.len.store(range.len() as u32, Ordering::Relaxed);
    order.full.store(true, Ordering::Release);
    IN.store(number + 1, Ordering::Relaxed);
    Some((i, room))
}

/// The scale for [`upsample::narrow`] of a burst that is still being made, from
/// its first samples.
pub fn scale(some: &[Sample]) -> i16 {
    // From the mean power, as later symbols may have higher peaks.
    let power = some.iter().step_by(3).map(|s| s.re as i64 * s.re as i64 + s.im as i64 * s.im as i64).sum::<i64>();
    let mean = (power as u64 / (2 * some.len().div_ceil(3).max(1) as u64)).isqrt();
    upsample::narrowing(mean as u32)
}

/// Tells that the first `there` samples of a burst are in its place.
pub fn more(order: usize, there: usize) {
    QUEUE[order].there.store(there as u32, Ordering::Release);
}

/// Groups that a burst becomes, and the chunks that takes.
const fn groups(len: usize) -> usize {
    ((len + TAIL) * GROUPS_PER.0).div_ceil(GROUPS_PER.1)
}
const GROUPS_PER: (usize, usize) = (CHUNK_GROUPS, CHUNK);

/// What is next to be sent.
pub struct Next {
    order: usize,
    /// When its first sample is due, in cycles.
    due: u32,
    len: usize,
}

impl Next {
    /// True if it has to be prepared before `then`.
    #[inline(always)]
    pub fn before(&self, then: u32) -> bool {
        (self.due.wrapping_sub(self.prepare()).wrapping_sub(then) as i32) < 0
    }

    #[inline(always)]
    fn prepare(&self) -> u32 {
        PREPARE + PREPARE_GROUP * groups(self.len).min(GROUPS + AHEAD) as u32
    }
}

/// The next order, if there is one that is not more than some seconds ahead.
/// Sample number `sample` was due at `then`, in cycles. Drops what is too late.
#[inline(always)]
pub fn next(sample: u64, then: u32) -> Option<Next> {
    let number = OUT.load(Ordering::Relaxed);
    let i = number as usize % ORDERS;
    let order = &QUEUE[i];
    if !order.full.load(Ordering::Acquire) {
        return None;
    }
    let ahead = (order.at.load() as i64 - sample as i64) * BURST_CYCLES.0 / BURST_CYCLES.1;
    let Ok(ahead) = i32::try_from(ahead) else { return None };
    let next = Next { order: i, due: then.wrapping_add(ahead as u32), len: order.len.load(Ordering::Relaxed) as usize };
    if (next.due.wrapping_sub(cycles()) as i32) < (next.prepare() - 15_000) as i32 {
        LATE.store(LATE.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
        over(i);
        return None;
    }
    Some(next)
}

/// Frees the place of an order.
fn over(order: usize) {
    OUT.store(OUT.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
    QUEUE[order].full.store(false, Ordering::Release);
}

/// Memory for bringing a burst to the rate it is played at.
#[repr(C, align(64))]
pub struct Chunks {
    /// One is used while the other one is loaded.
    chunks: [Chunk; 2],
}

/// Samples, with the last ones of the chunk before in front, and room behind
/// for what is loaded to end a little late.
#[repr(C, align(32))]
struct Chunk([Sample; TAIL + CHUNK + 4]);

/// Makes the groups of a burst one after the other.
struct Maker<'a> {
    chunks: &'a mut [Chunk; 2],
    copy: &'a mut Copier,
    /// The burst in external memory.
    from: *const Sample,
    len: usize,
    order: &'static Order,
    /// Two bytes a sample outside, and for either chunk how many of those are
    /// loaded and still to be widened.
    narrow: bool,
    widen: [usize; 2],
    /// Number of the last chunk that was started on, and one.
    loaded: usize,
    /// Groups made, and those there are.
    made: usize,
    all: usize,
}

impl Maker<'_> {
    /// Starts to load a chunk, if there is anything in it. If what is in it has
    /// not been made yet, it waits for that or does nothing.
    #[inline(always)]
    fn load(&mut self, chunk: usize, wait: bool) {
        if self.loaded > chunk {
            return;
        }
        // The first one has no chunk before it that its tail could come from.
        let to = &mut self.chunks[chunk % 2].0[if chunk == 0 { START } else { TAIL }..TAIL + CHUNK];
        let first = if chunk == 0 { 0 } else { chunk * CHUNK + TAIL - START };
        if first < self.len {
            let bytes = size_of_val(to).min((self.len - first) * size_of::<Sample>());
            let needed = (first + bytes / size_of::<Sample>()) as u32;
            let start = cycles();
            while self.order.there.load(Ordering::Acquire) < needed {
                if !wait {
                    return;
                }
                // Better something wrong than a standstill.
                if cycles().wrapping_sub(start) > 240_000 {
                    LATE.store(LATE.load(Ordering::Relaxed) + 1_000, Ordering::Relaxed);
                    break;
                }
            }
            if self.narrow {
                // Whole vectors, which for the first chunk start before the
                // burst, go to the second half of where they are widened.
                let (lead, at) = if chunk == 0 { (START, 0) } else { (0, TAIL) };
                let count = bytes / size_of::<Sample>() + lead;
                let whole = count.next_multiple_of(8);
                let wanted = (self.from as usize + 2 * first).wrapping_sub(2 * lead);
                // What is read from outside starts on a multiple of 4 bytes.
                let early = wanted % 4;
                let all = self.chunks[chunk % 2].0.as_mut_ptr().cast::<u8>();
                // SAFETY: within the chunk, with its room behind. What is read
                // too much is memory outside as well.
                unsafe {
                    let raw = all.add(size_of::<Sample>() * at + 2 * whole).sub(early);
                    self.copy.start(
                        (wanted - early) as *const Sample,
                        raw.cast(),
                        (2 * count + early).next_multiple_of(4),
                    );
                }
                self.widen[chunk % 2] = whole;
            } else {
                // SAFETY: both hold as much, and nobody uses `to` before it was
                // waited for. `copy` stays where it is.
                unsafe { self.copy.start(self.from.add(first), to.as_mut_ptr(), bytes) };
            }
        }
        self.loaded = chunk + 1;
    }

    /// Waits for a chunk and makes it ready.
    #[inline(always)]
    fn ready(&mut self, chunk: usize) {
        self.load(chunk, true);
        self.copy.finish();
        let gain = self.order.gain.load(Ordering::Relaxed) as i16;
        let samples = &mut self.chunks[chunk % 2].0;
        let widen = core::mem::take(&mut self.widen[chunk % 2]);
        if widen > 0 {
            let at = if chunk == 0 { 0 } else { TAIL };
            upsample::widen(&mut samples[at..at + widen]);
        }
        let first = chunk * CHUNK;
        // Silence before and after the burst.
        if chunk == 0 {
            samples[..START].fill(Sample::ZERO);
        }
        samples[(self.len + START).saturating_sub(first).min(TAIL + CHUNK)..].fill(Sample::ZERO);
        // The tail has been done with its chunk. Narrow samples come back as
        // loud as they go.
        if !self.narrow {
            upsample::amplify(&mut samples[if chunk == 0 { 0 } else { TAIL }..], gain);
        }
    }

    /// Makes the next groups; silence after the last one.
    #[esp_hal::ram]
    fn make(&mut self, mut out: &mut [[u32; GROUP]]) {
        while !out.is_empty() && self.made < self.all {
            let (chunk, first) = (self.made / CHUNK_GROUPS, self.made % CHUNK_GROUPS);
            if first == 0 {
                self.ready(chunk);
                self.load(chunk + 1, false);
                let (a, b) = self.chunks.split_at_mut(1);
                let (this, next) = if chunk % 2 == 0 { (&a[0], &mut b[0]) } else { (&b[0], &mut a[0]) };
                next.0[..TAIL].copy_from_slice(&this.0[CHUNK..CHUNK + TAIL]);
            }
            let count = out.len().min(CHUNK_GROUPS - first).min(self.all - self.made);
            let (now, rest) = out.split_at_mut(count);
            let input = &self.chunks[chunk % 2].0[START - BEFORE + upsample::used(first)..];
            upsample::fill(input, first, now);
            self.made += count;
            out = rest;
        }
        out.fill([0; GROUP]);
    }
}

/// Sends a burst, and leaves the radio ready to receive. Recording has to be
/// off. `free` is the use of memory with none of it for the engine.
#[esp_hal::ram]
pub fn play(next: Next, work: &mut Chunks, copy: &mut Copier, free: u32) {
    let step = STEP.load(Ordering::Relaxed);
    let start = cycles();
    if step != SILENT {
        radio::turn_to_transmit();
    }
    TURNS[0].store(cycles().wrapping_sub(start), Ordering::Relaxed);

    let order = &QUEUE[next.order];
    let from = order.from.load(Ordering::Relaxed) as *const Sample;
    let all = groups(next.len);
    let narrow = order.narrow.load(Ordering::Relaxed);
    let mut maker = Maker {
        chunks: &mut work.chunks,
        copy,
        from,
        len: next.len,
        order,
        narrow,
        widen: [0; 2],
        loaded: 0,
        made: 0,
        all,
    };
    maker.load(0, false);

    // Some groups of a bank at a time.
    let mut fill = |i: usize, from: usize, count: usize| {
        // SAFETY: whole groups in a bank that the engine does not have.
        let bank = unsafe { core::slice::from_raw_parts_mut(BANKS[i % 2].0 as *mut [u32; GROUP], GROUPS) };
        // Some silence after the end is enough, as the engine is stopped then.
        let count = (all + SILENCE).saturating_sub(i * GROUPS + from).min(count);
        maker.make(&mut bank[from..from + count]);
    };
    let at = |group: usize| next.due.wrapping_add((group * GROUP) as u32 * CYCLES);
    let note = |i: usize, until: u32| LEFT[i.min(2)].store(until.wrapping_sub(cycles()), Ordering::Relaxed);
    let banks = all.div_ceil(GROUPS);
    let start = cycles();
    fill(0, 0, GROUPS);
    FILLED.store(cycles().wrapping_sub(start), Ordering::Relaxed);
    if banks > 1 {
        // It takes a little longer to fill a bank than to play one. No more
        // than this, as a burst that is still being made has to be there.
        fill(1, 0, AHEAD);
    }
    note(0, next.due);
    let left = next.due.wrapping_sub(cycles()) as i32;
    LEAST.store(left.min(LEAST.load(Ordering::Relaxed) as i32) as u32, Ordering::Relaxed);
    start_bank(free | BANKS[0].1, next.due);
    for i in 1..banks {
        if i > 1 {
            fill(i, 0, GROUPS);
        } else {
            fill(i, AHEAD, GROUPS - AHEAD);
        }
        let change = at(i * GROUPS);
        note(i, change);
        start_bank(free | BANKS[i % 2].1, change);
    }
    wait(at(all));
    poke(CONTROL, 0);
    poke(radio::MEMORY_USE, free);

    let start = cycles();
    if step != SILENT {
        radio::turn_to_receive();
    }
    TURNS[1].store(cycles().wrapping_sub(start), Ordering::Relaxed);
    PLAYED.store(PLAYED.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
    over(next.order);
}

/// Gives the engine the memory that it may use, and starts it at `at`.
#[esp_hal::ram]
fn start_bank(memory: u32, at: u32) {
    let go = radio::RUN | (ROUND - HOLE) as u32;
    wait(at.wrapping_sub(AWAY));
    poke(CONTROL, 0);
    poke(radio::MEMORY_USE, memory);
    wait(at);
    poke(CONTROL, go);
    poke(CONTROL, go | radio::TRIGGER);
    poke(CONTROL, go);
}
