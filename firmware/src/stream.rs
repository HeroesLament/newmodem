//! Records without a gap. One processor does nothing else: it has the engine
//! go round and round its bank, changes to the other bank now and then, and
//! converts what is in the one that is free. The last 19 ms are kept, in the
//! external memory, for the other processor to take from.
//!
//! The same processor sends what it is [asked](send) to. It stops recording
//! for that, as both ways need the same memory, and goes on afterwards.

use core::arch::asm;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use nrwave::phy::kernel::Lanes;
use nrwave::phy::resample::Raw;
use nrwave::radio::Sample;

use crate::play;
use crate::radio::{self, clock, poke};

/// The two banks, and their bits in [`radio::MEMORY_USE`]. The processors
/// cannot read a bank while the engine has it.
pub(crate) const BANKS: [(usize, u32); 2] = [(0x3fcc_0000, 1 << 1), (0x3fcd_0000, 1 << 2)];
/// Words in a bank, after which the engine starts again at its beginning.
pub(crate) const ROUND: usize = 16_384;
/// A count that it does not reach, so that it never stops.
const FOR_EVER: u32 = 32_000;

/// Samples of the engine between changes: 0.2 ms.
const PIECE: usize = 3_200;
/// What they are converted to.
const CONVERTED: usize = PIECE / 25 * 12;
/// Samples at both ends of a piece that go to both banks. The filter needs some
/// of the next piece, and the moment of the change is not known exactly.
const OVERLAP: usize = 64;
/// Samples of the next piece that are unpacked, in whole vectors.
const MORE: usize = 8;

/// Pieces that are kept.
const PIECES: usize = 96;
/// Converted samples that are kept.
pub const KEPT: usize = PIECES * CONVERTED;

/// Pieces that have been converted since the start.
static DONE: AtomicU32 = AtomicU32::new(0);
/// When the first one started.
static START: Moment = Moment::new();
static WANTED: AtomicBool = AtomicBool::new(false);
static RUNNING: AtomicBool = AtomicBool::new(false);
/// Longest time from the end of a piece to the end of its conversion, in ticks.
static SLOWEST: AtomicU32 = AtomicU32::new(0);
/// Times that a piece was converted too late, so that some is missing.
static MISSED: AtomicU32 = AtomicU32::new(0);

/// This chip has no atomic values of 64 bits. Written while nobody reads.
pub(crate) struct Moment([AtomicU32; 2]);

impl Moment {
    pub(crate) const fn new() -> Self {
        Self([AtomicU32::new(0), AtomicU32::new(0)])
    }
    pub(crate) fn store(&self, v: u64) {
        self.0[0].store(v as u32, Ordering::Relaxed);
        self.0[1].store((v >> 32) as u32, Ordering::Release);
    }
    pub(crate) fn load(&self) -> u64 {
        let high = self.0[1].load(Ordering::Acquire);
        (high as u64) << 32 | self.0[0].load(Ordering::Relaxed) as u64
    }
}

/// What the recorder works on. It is in memory that the other processor has
/// nothing in, as they would hold each other up.
#[repr(C, align(64))]
pub union Work {
    record: core::mem::ManuallyDrop<Pieces>,
    play: core::mem::ManuallyDrop<play::Chunks>,
}

#[repr(C, align(64))]
struct Pieces {
    /// A piece as it comes, unpacked.
    unpacked: [Lanes; (PIECE + MORE) / 4],
    /// What it is converted to, before it goes out.
    converted: Aligned,
}

#[repr(C, align(32))]
struct Aligned([Sample; CONVERTED]);

/// First and last sample (and one) of the latest time that nothing was recorded.
static GAP: [Moment; 2] = [Moment::new(), Moment::new()];

/// What a processor does that only records and plays. `ring` is where the converted
/// samples go, with room for [`KEPT`].
///
/// # Safety
/// Nothing else may use the banks from the first [`start`] on, and only one
/// processor may run this. `work` may hold anything.
pub unsafe fn run(ring: *mut Sample, work: &mut Work) -> ! {
    loop {
        if WANTED.load(Ordering::Acquire) {
            RUNNING.store(true, Ordering::Release);
            record(ring, work);
            RUNNING.store(false, Ordering::Release);
        }
    }
}

/// Starts recording, and waits until it runs.
pub fn start() {
    DONE.store(0, Ordering::Relaxed);
    GAP.iter().for_each(|g| g.store(0));
    play::forget();
    SLOWEST.store(0, Ordering::Relaxed);
    MISSED.store(0, Ordering::Relaxed);
    WANTED.store(true, Ordering::Release);
    while done() == 0 {}
}

/// Stops, so that the radio can be used in another way.
pub fn stop() {
    WANTED.store(false, Ordering::Release);
    while RUNNING.load(Ordering::Acquire) {}
}

/// Converted samples since the start.
pub fn done() -> u64 {
    DONE.load(Ordering::Acquire) as u64 * CONVERTED as u64
}

/// The time of the first one, in ticks.
pub fn started() -> u64 {
    START.load()
}

/// How the recorder did since the last time this was asked: longest time in
/// ticks from the end of a piece until it was converted, of the 3,200 there are;
/// pieces that came too late; and for each [step](STEPS) the mean and the
/// longest time.
pub fn load() -> (u32, u32, [(u32, u32); STEPS]) {
    let count = COUNT.swap(0, Ordering::Relaxed).max(1);
    let steps =
        core::array::from_fn(|i| (SUMS[i].swap(0, Ordering::Relaxed) / count, PEAKS[i].swap(0, Ordering::Relaxed)));
    (SLOWEST.swap(0, Ordering::Relaxed), MISSED.swap(0, Ordering::Relaxed), steps)
}

/// Unpacking, converting, waiting for the copy of the last piece, and starting
/// that of this one.
const STEPS: usize = 4;
static SUMS: [AtomicU32; STEPS] = [const { AtomicU32::new(0) }; STEPS];
static PEAKS: [AtomicU32; STEPS] = [const { AtomicU32::new(0) }; STEPS];
static COUNT: AtomicU32 = AtomicU32::new(0);

/// Cycles of the processor in a tick.
pub(crate) const CYCLES: u32 = 15;

#[inline(always)]
pub(crate) fn cycles() -> u32 {
    let count: u32;
    // SAFETY: reads a counter.
    unsafe { asm!("rsr.ccount {0}", out(reg) count, options(nomem, nostack)) };
    count
}

/// Waits for a number of [`cycles`].
#[inline(always)]
pub(crate) fn wait(until: u32) {
    while (until.wrapping_sub(cycles()) as i32) > 0 {}
}

#[esp_hal::ram]
fn record(ring: *mut Sample, outer: &mut Work) {
    let mut raw = Raw::default();
    let mut copy = Copier::new(4);
    let free = radio::peek(radio::MEMORY_USE) & !0xf;
    // Both processors cannot read the clock at the same time. The other one
    // waits now; from here on this one counts its cycles.
    let start = clock() + 800;
    let mut end = cycles().wrapping_add(800 * CYCLES);
    listen(free | BANKS[0].1, end);
    START.store(start);
    let (mut n, mut place) = (0u32, 0);
    let mut from = 0;
    while WANTED.load(Ordering::Relaxed) {
        // SAFETY: plain numbers; whatever is in them is written over.
        let work = unsafe { &mut *outer.record };
        let (this, next) = (BANKS[n as usize % 2], BANKS[(n as usize + 1) % 2]);
        end = end.wrapping_add(PIECE as u32 * CYCLES);
        // Both for a moment, then only the next one.
        wait(end.wrapping_sub(OVERLAP as u32 * CYCLES));
        poke(radio::MEMORY_USE, free | this.1 | next.1);
        wait(end.wrapping_add(OVERLAP as u32 * CYCLES));
        poke(radio::MEMORY_USE, free | next.1);

        let t0 = cycles();
        // The piece may go over the end of the bank.
        let first = (ROUND - from).min(PIECE + MORE) / 4;
        // SAFETY: the engine has left this bank, and will not be back before
        // the next change. Both parts are within it and start on a vector.
        let part = |at: usize, len: usize| unsafe {
            core::slice::from_raw_parts((this.0 as *const [u32; 4]).add(at / 4), len)
        };
        let (start, rest) = work.unpacked.split_at_mut(first);
        Raw::unpack(part(from, first), start);
        Raw::unpack(part(0, rest.len()), rest);
        // The last piece is on its way out while this one is written over it.
        // That is fine, as it leaves at twice the speed at which this one
        // comes, and has a head start. It is there before this one is done.
        let t1 = cycles();
        raw.convert(&work.unpacked, &mut work.converted.0);
        let t2 = cycles();
        copy.finish();
        let t3 = cycles();
        DONE.store(n, Ordering::Release);

        // SAFETY: the piece is within the ring. The other processor may be
        // reading it only if it is 19 ms behind, which it finds out afterwards.
        unsafe { copy.start(work.converted.0.as_ptr(), ring.add(place), size_of::<Aligned>()) };
        from = (from + PIECE) % ROUND;
        place = (place + CONVERTED) % KEPT;
        n += 1;
        let mut last = t0;
        for (i, t) in [t1, t2, t3, cycles()].into_iter().enumerate() {
            let took = t.wrapping_sub(last) / CYCLES;
            last = t;
            SUMS[i].store(SUMS[i].load(Ordering::Relaxed) + took, Ordering::Relaxed);
            if took > PEAKS[i].load(Ordering::Relaxed) {
                PEAKS[i].store(took, Ordering::Relaxed);
            }
        }
        COUNT.store(COUNT.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
        let took = cycles().wrapping_sub(end) / CYCLES;
        if took > SLOWEST.load(Ordering::Relaxed) {
            SLOWEST.store(took, Ordering::Relaxed);
        }
        if took > (PIECE - OVERLAP) as u32 {
            MISSED.store(MISSED.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
        }

        let Some(order) = play::next(n as u64 * CONVERTED as u64, end) else { continue };
        if !order.before(end.wrapping_add((2 * PIECE) as u32 * CYCLES)) {
            // There is time to record another piece.
            continue;
        }
        copy.finish();
        DONE.store(n, Ordering::Release);
        poke(radio::CONTROL, 0);
        poke(radio::MEMORY_USE, free);
        // SAFETY: plain numbers, and the pieces are not used any more.
        play::play(order, unsafe { &mut *outer.play }, &mut copy, free);
        // Goes on with the next whole piece.
        let mut m = n;
        while (end.wrapping_sub(cycles()) as i32) < play::TURN as i32 {
            end = end.wrapping_add(PIECE as u32 * CYCLES);
            m += 1;
        }
        GAP[0].store(n as u64 * CONVERTED as u64);
        GAP[1].store(m as u64 * CONVERTED as u64);
        listen(free | BANKS[m as usize % 2].1, end);
        DONE.store(m, Ordering::Release);
        (n, from, place) = (m, 0, m as usize % PIECES * CONVERTED);
    }
    copy.finish();
    poke(radio::CONTROL, 0);
    poke(radio::MEMORY_USE, free);
}

/// Starts the engine at `at`, with the memory that it may use. In RAM, because
/// waiting for code from flash would make it late now and then.
#[esp_hal::ram]
fn listen(memory: u32, at: u32) {
    let go = radio::RUN | radio::RATE_16M | FOR_EVER;
    poke(radio::CONTROL, 0);
    poke(radio::SOURCE, radio::RECEIVED);
    poke(radio::MEMORY_USE, memory);
    wait(at);
    poke(radio::CONTROL, go);
    poke(radio::CONTROL, go | radio::TRIGGER);
    poke(radio::CONTROL, go);
}

/// Copies a piece to the external memory, next to the processor and past its
/// cache, with a channel of the chip's DMA engine.
pub(crate) struct Copier {
    channel: usize,
    /// Lists of parts: where from, and where to.
    lists: [[Part; PARTS]; 2],
    running: bool,
}

/// A part of a list, as the engine reads it: sizes and flags, the place, and
/// the next part.
#[repr(C, align(4))]
#[derive(Clone, Copy)]
struct Part([u32; 3]);

/// Most bytes in a part: less than 4,096, and whole blocks of the external
/// memory.
const PART: usize = 3_840;
/// Most parts, which is enough for a slot.
const PARTS: usize = 8;
const _: () = assert!(size_of::<[Sample; nrwave::phy::SLOT]>() <= PARTS * PART);
/// Bytes in a block of the external memory.
pub(crate) const BLOCK: usize = 32;

impl Copier {
    /// Distances of the channels, and of the half that reads memory from the
    /// one that writes it.
    const CHANNEL: usize = 0xc0;
    const OUT: usize = 0x60;
    /// From the start of either half.
    const INTERRUPTS: usize = 0x08;
    const CLEAR: usize = 0x14;
    const LINK: usize = 0x20;
    const PRIORITY: usize = 0x44;
    const PERIPHERAL: usize = 0x48;
    /// The last part has been written.
    const COMPLETE: u32 = 1 << 1;

    /// `channel` is 0 to 4, and not used for anything else.
    pub(crate) fn new(channel: usize) -> Self {
        Self::with_blocks(channel, 1)
    }

    /// Like [`new`](Self::new), writing external memory in blocks of 16 bytes
    /// times 2 to the power of `size`: 0 to 2. What is copied has to be whole
    /// blocks.
    pub(crate) fn with_blocks(channel: usize, size: u32) -> Self {
        let input = 0x6003_f000 + channel * Self::CHANNEL;
        let output = input + Self::OUT;
        const CLOCKS: usize = 0x600c_001c;
        const RESETS: usize = 0x600c_0024;
        const DMA: u32 = 1 << 6;
        const MISC: usize = 0x6003_f3c8;
        // SPI2 or SPI3, which nobody uses. Both ends need the same, another one
        // than other channels, and one that is allowed to use the memory.
        let nobody = channel as u32 % 2;
        poke(CLOCKS, radio::peek(CLOCKS) | DMA);
        poke(RESETS, radio::peek(RESETS) & !DMA);
        poke(MISC, radio::peek(MISC) | 1 << 3);
        // From memory to memory, in bursts, and blocks of 32 bytes outside.
        poke(input, 1 << 4 | 0b1100);
        poke(input + 4, size << 13);
        poke(input + Self::PERIPHERAL, nobody);
        poke(output, 0b11_1000);
        poke(output + 4, 1 << 13);
        poke(output + Self::PERIPHERAL, nobody);
        // The recorder has the highest one, and cannot wait.
        poke(input + Self::PRIORITY, channel as u32 * 2);
        poke(output + Self::PRIORITY, channel as u32 * 2);
        Self { channel: input, lists: [[Part([0; 3]); PARTS]; 2], running: false }
    }

    /// Copies `bytes`, in whole blocks if it is to the external memory, which
    /// `to` then has to be the start of one of.
    ///
    /// # Safety
    /// Both have to hold as much. The lists must stay where they are until
    /// [`finish`](Self::finish).
    #[inline(always)]
    pub(crate) unsafe fn start(&mut self, from: *const Sample, to: *mut Sample, bytes: usize) {
        for (list, place) in self.lists.iter_mut().zip([to as usize, from as usize]) {
            let first = list.as_ptr() as usize;
            let count = bytes.div_ceil(PART);
            for (i, part) in list[..count].iter_mut().enumerate() {
                let size = (bytes - i * PART).min(PART) as u32;
                let (flags, next) =
                    if i + 1 == count { (0b11, 0) } else { (0b10, first + (i + 1) * size_of::<Part>()) };
                *part = Part([flags << 30 | size | size << 12, (place + i * PART) as u32, next as u32]);
            }
        }
        for half in [self.channel, self.channel + Self::OUT] {
            let conf = radio::peek(half);
            poke(half, conf | 1);
            poke(half, conf & !1);
            poke(half + Self::CLEAR, !0);
        }
        let place = |list: &[Part; PARTS]| list.as_ptr() as u32 & 0xf_ffff;
        poke(self.channel + Self::LINK, place(&self.lists[0]) | 1 << 22);
        poke(self.channel + Self::OUT + Self::LINK, place(&self.lists[1]) | 1 << 21);
        self.running = true;
    }

    #[inline(always)]
    pub(crate) fn finish(&mut self) {
        let start = cycles();
        while self.running && radio::peek(self.channel + Self::INTERRUPTS) & Self::COMPLETE == 0 {
            // It should not take that long. Better a hole than a standstill.
            if cycles().wrapping_sub(start) > 480_000 {
                MISSED.store(MISSED.load(Ordering::Relaxed) + 1_000_000, Ordering::Relaxed);
                break;
            }
        }
        self.running = false;
    }
}

/// Has the cache forget what it has of some samples, as they came past it.
fn forget(from: usize, samples: usize) {
    /// Bytes in a line of it.
    const LINE: usize = 32;
    unsafe extern "C" {
        /// In the chip's ROM.
        fn Cache_Invalidate_Addr(from: u32, bytes: u32) -> i32;
    }
    let start = from & !(LINE - 1);
    let end = (from + samples * size_of::<Sample>()).next_multiple_of(LINE);
    // SAFETY: nobody writes to the ring through the cache, so nothing is lost.
    unsafe { Cache_Invalidate_Addr(start as u32, (end - start) as u32) };
}

/// Copies converted samples from number `at` on. The caller has made sure that
/// they are [`done`]. False if they were written over meanwhile.
///
/// # Safety
/// `ring` has to be the one given to [`run`].
pub unsafe fn copy(ring: *const Sample, at: u64, out: &mut [Sample]) -> bool {
    let gap = GAP.each_ref().map(Moment::load);
    let place = (at % KEPT as u64) as usize;
    let first = out.len().min(KEPT - place);
    let rest = out.len() - first;
    forget(ring as usize + place * size_of::<Sample>(), first);
    if rest > 0 {
        forget(ring as usize, rest);
    }
    // SAFETY: within the ring. If it is being written to, the result is not
    // used.
    unsafe {
        ring.add(place).copy_to_nonoverlapping(out.as_mut_ptr(), first);
        ring.copy_to_nonoverlapping(out.as_mut_ptr().add(first), rest);
    }
    // There is nothing but silence from the time of sending.
    let [start, end] = gap.map(|g| (g.max(at) - at).min(out.len() as u64) as usize);
    out[start..end].fill(Sample::ZERO);
    at + KEPT as u64 >= done() + CONVERTED as u64
}
