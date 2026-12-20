//! Counts of what a phone did with what it was given, to be read from outside
//! while it runs: how many blocks it was sent and how many it answered, how
//! many permissions it had and how many it used, and where the rest went.
//!
//! One table for the one phone of a firmware, so that the radio underneath can
//! count in it as well. Counting costs one addition.

use core::sync::atomic::{AtomicU32, Ordering};

/// What is counted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Count {
    /// Blocks the cell announced to this phone.
    Assigned,
    /// Of them, new ones that could be read.
    Good,
    /// Of them, new ones that could not be read.
    Bad,
    /// Of them, ones that had been read before.
    Repeated,
    /// Answers planned, one for each announced block.
    Answers,
    /// Answers not planned, as two were for that slot already.
    AnswersOver,
    /// Answers planned for a slot that had been decided before.
    AnswersTooLate,
    /// Answers that went into an uplink block.
    AnswersInBlock,
    /// Answers that went on their own.
    AnswersAlone,
    /// Answers dropped, as their slot has downlink symbols.
    AnswersDownlink,
    /// Answers dropped for want of a place to send them.
    AnswersNoPlace,
    /// Permissions to send a block that were heard.
    Granted,
    /// Of them, ones without a time to send at.
    GrantNoTime,
    /// Of them, ones for a block that cannot be made.
    GrantBad,
    /// Uplink blocks handed to the radio.
    Blocks,
    /// Requests for permission on their own.
    Requests,
    /// Pings sent.
    Pinged,
    /// Pings that came back.
    Ponged,
    /// By the radio: bursts handed over in time.
    Sent,
    /// By the radio: bursts left out as too late.
    SentLate,
    /// By the radio: blocks made while they are sent.
    Made,
    /// By the radio: such blocks left out as too late.
    MadeLate,
    /// By the radio: bursts for which there was no room.
    Full,
    /// Slots the phone went through while connected.
    Slots,
    /// Of them, ones it came to more than two slots after they ended.
    Behind,
    /// Connections given up, as the cell no longer answered requests.
    Lost,
    /// Bursts with answers that the radio left out as too late.
    LateAnswers,
    /// Bursts with only a request that the radio left out as too late.
    LateRequests,
    /// Slots decided ahead of their turn, as time for them was running out.
    Hurried,
}

/// Their names, in order.
pub const NAMES: [&str; 29] = [
    "assigned",
    "good",
    "bad",
    "repeated",
    "answers",
    "answers_over",
    "answers_too_late",
    "answers_in_block",
    "answers_alone",
    "answers_downlink",
    "answers_no_place",
    "granted",
    "grant_no_time",
    "grant_bad",
    "blocks",
    "requests",
    "pinged",
    "ponged",
    "sent",
    "sent_late",
    "made",
    "made_late",
    "full",
    "slots",
    "behind",
    "lost",
    "late_answers",
    "late_requests",
    "hurried",
];

static COUNTS: [AtomicU32; NAMES.len()] = [const { AtomicU32::new(0) }; NAMES.len()];
/// The least time a burst had to spare, in samples: negative if too late.
static TIGHTEST: AtomicU32 = AtomicU32::new(i32::MAX as u32);

/// Counts one.
#[inline]
pub fn count(what: Count) {
    add(what, 1);
}

/// Counts `n`.
#[inline]
pub fn add(what: Count, n: u32) {
    let counter = &COUNTS[what as usize];
    counter.store(counter.load(Ordering::Relaxed).wrapping_add(n), Ordering::Relaxed);
}

/// Commands from the cell to change the power, by what they say: 1 dB less,
/// the same, 1 dB more, 3 dB more.
static COMMANDS: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];

/// Notes a command for `decibels` more power.
#[inline]
pub fn command(decibels: i8) {
    let c = &COMMANDS[match decibels {
        ..0 => 0,
        0 => 1,
        1 => 2,
        _ => 3,
    }];
    c.store(c.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
}

/// Commands since this was last asked: for 1 dB less, the same, 1 dB more
/// and 3 dB more.
pub fn commands() -> [u32; 4] {
    COMMANDS.each_ref().map(|c| c.swap(0, Ordering::Relaxed))
}

/// Notes the time a burst had to spare, in samples.
#[inline]
pub fn spare(samples: i64) {
    let samples = samples.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    if samples < TIGHTEST.load(Ordering::Relaxed) as i32 {
        TIGHTEST.store(samples as u32, Ordering::Relaxed);
    }
}

/// The most samples the phone came to a slot after its end, since last asked.
static LATEST: AtomicU32 = AtomicU32::new(i32::MIN as u32);
/// What it is now: samples by which the phone sends early, and requests in a
/// row that the cell did not answer.
static ADVANCE: AtomicU32 = AtomicU32::new(0);
static ASKED: AtomicU32 = AtomicU32::new(0);

/// Notes how long after its end the phone came to a slot, in samples.
#[inline]
pub fn behind(samples: i64) {
    let samples = samples.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    if samples > LATEST.load(Ordering::Relaxed) as i32 {
        LATEST.store(samples as u32, Ordering::Relaxed);
    }
}

/// Notes by how many samples the phone sends early, and how many requests in
/// a row went unanswered.
#[inline]
pub fn state(advance: i64, asked: u32) {
    ADVANCE.store(advance as u32, Ordering::Relaxed);
    ASKED.store(asked, Ordering::Relaxed);
}

/// The most samples the phone came to a slot after its end since this was
/// last asked, the samples by which it sends early, and the requests in a row
/// that went unanswered.
pub fn gauges() -> (i32, i32, u32) {
    let latest = LATEST.swap(i32::MIN as u32, Ordering::Relaxed) as i32;
    (latest, ADVANCE.load(Ordering::Relaxed) as i32, ASKED.load(Ordering::Relaxed))
}

/// The longest that each step of a slot took since last asked, in samples:
/// hearing, fetching, blocks that are due, deciding what to send, other
/// blocks, and reading.
static LONGEST: [AtomicU32; 6] = [const { AtomicU32::new(0) }; 6];

/// Notes how long step `i` of a slot took, in samples.
#[inline]
pub fn step(i: usize, samples: u32) {
    if samples > LONGEST[i].load(Ordering::Relaxed) {
        LONGEST[i].store(samples, Ordering::Relaxed);
    }
}

/// The longest each step of a slot took since this was last asked, in samples.
pub fn steps() -> [u32; 6] {
    LONGEST.each_ref().map(|l| l.swap(0, Ordering::Relaxed))
}

/// For slots with nothing for the phone, with a permission and with a block:
/// how many there were since last asked, and the samples each step took in all.
static KINDS: [[AtomicU32; 7]; 3] = [const { [const { AtomicU32::new(0) }; 7] }; 3];

/// Notes a slot of `kind` (0 with nothing for the phone, 1 with a permission,
/// 2 with a block) and what its steps took, in samples.
#[inline]
pub fn slot(kind: usize, took: [u32; 6]) {
    let sums = &KINDS[kind];
    sums[0].store(sums[0].load(Ordering::Relaxed) + 1, Ordering::Relaxed);
    for (sum, took) in sums[1..].iter().zip(took) {
        sum.store(sum.load(Ordering::Relaxed).wrapping_add(took), Ordering::Relaxed);
    }
}

/// For each kind of slot, how many there were since this was last asked and
/// the mean of each step, in samples.
pub fn kinds() -> [(u32, [u32; 6]); 3] {
    KINDS.each_ref().map(|sums| {
        let count = sums[0].swap(0, Ordering::Relaxed);
        (count, core::array::from_fn(|i| sums[i + 1].swap(0, Ordering::Relaxed) / count.max(1)))
    })
}

/// The last things the phone did, each with a letter, a number and the time
/// in samples, kept in a ring until something [`trigger`]s: then a few more
/// are taken and the ring stands still until it is [`dump`]ed.
pub const TRACED: usize = 64;
static TRACE: [AtomicU32; TRACED] = [const { AtomicU32::new(0) }; TRACED];
static NEXT: AtomicU32 = AtomicU32::new(0);
/// 0 while it runs, 1 when it stands still, more while the last ones come.
static STILL: AtomicU32 = AtomicU32::new(0);
/// Things noted after what triggered.
const AFTER: u32 = 20;
/// The letters there are. Memory is short where this runs, so one takes four
/// bits, its number eight, and the time twenty.
const LETTERS: &[u8; 15] = b"SBHFDATRYycnmlf";

/// Notes that `what`, one of `SBHFDATRYy`, happened at `time`, with the last
/// eight bits of `number`.
#[inline]
pub fn trace(what: u8, number: u32, time: u64) {
    let still = STILL.load(Ordering::Relaxed);
    if still == 1 {
        return;
    }
    if still > 1 {
        STILL.store(still - 1, Ordering::Relaxed);
    }
    let letter = LETTERS.iter().position(|&l| l == what).unwrap_or(0) as u32 + 1;
    let next = NEXT.load(Ordering::Relaxed);
    TRACE[next as usize % TRACED]
        .store(letter << 28 | (number & 0xff) << 20 | time as u32 & 0xf_ffff, Ordering::Relaxed);
    NEXT.store(next.wrapping_add(1), Ordering::Relaxed);
}

/// Where the time comes from for what is noted far from a radio.
static CLOCK: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// Sets the clock for [`mark`]: the time in samples, as the radio counts it.
pub fn clock(now: fn() -> u64) {
    CLOCK.store(now as usize, Ordering::Relaxed);
}

/// Notes that `what` happened now, if there is a clock: one of `cnmlf`, for
/// the channel worked out, the noise measured, the bits taken out, the block
/// decoded and the symbols made.
#[inline]
#[allow(unsafe_code)]
pub fn mark(what: u8, number: u32) {
    let clock = CLOCK.load(Ordering::Relaxed);
    if clock != 0 {
        // SAFETY: only `clock` writes it, with a function of this type.
        let now = unsafe { core::mem::transmute::<usize, fn() -> u64>(clock) };
        trace(what, number, now());
    }
}

/// Lets the trace stand still after a few more things.
#[inline]
pub fn trigger() {
    if STILL.load(Ordering::Relaxed) == 0 {
        STILL.store(AFTER + 1, Ordering::Relaxed);
    }
}

/// If the trace stands still: gives each thing in it to `each`, oldest first,
/// as letter, number and time in samples (of which the last twenty bits are
/// kept), and lets it run again.
pub fn dump(mut each: impl FnMut(u8, u32, u32)) -> bool {
    if STILL.load(Ordering::Relaxed) != 1 {
        return false;
    }
    let next = NEXT.load(Ordering::Relaxed) as usize;
    for i in 0..TRACED {
        let word = TRACE[(next + i) % TRACED].load(Ordering::Relaxed);
        if word != 0 {
            each(LETTERS[(word >> 28) as usize - 1], word >> 20 & 0xff, word & 0xf_ffff);
        }
    }
    STILL.store(0, Ordering::Relaxed);
    true
}

/// Blocks that were decoded after 1, 2, ... 8 times round the checks, since
/// last asked; the rows of checks they had in all; and how many did not begin
/// with the first version.
static ROUNDS: [AtomicU32; 10] = [const { AtomicU32::new(0) }; 10];

/// Notes a block decoded after going round `times`, with `rows` of checks,
/// begun with `version`.
#[inline]
pub fn rounds(times: u32, rows: u32, version: u32) {
    let bump = |c: &AtomicU32, n: u32| c.store(c.load(Ordering::Relaxed) + n, Ordering::Relaxed);
    bump(&ROUNDS[(times as usize).clamp(1, 8) - 1], 1);
    bump(&ROUNDS[8], rows);
    bump(&ROUNDS[9], (version != 0) as u32);
}

/// Blocks decoded after 1 to 8 times round since this was last asked, the sum
/// of their rows, and how many did not begin with the first version.
pub fn decoded() -> [u32; 10] {
    ROUNDS.each_ref().map(|c| c.swap(0, Ordering::Relaxed))
}

/// One count as it is now.
pub fn get(what: Count) -> u32 {
    COUNTS[what as usize].load(Ordering::Relaxed)
}

/// All counts since the phone started, and the least time to spare since
/// this was last asked.
pub fn read() -> ([u32; NAMES.len()], i32) {
    (COUNTS.each_ref().map(|c| c.load(Ordering::Relaxed)), TIGHTEST.swap(i32::MAX as u32, Ordering::Relaxed) as i32)
}

/// Cell measurements for event A3: the serving cell's level, the best
/// neighbour's identity and level (quarter decibels, filtered, on the
/// receiver's scale; `i32::MIN` for none), and reports sent.
static MEASURED: [AtomicU32; 4] =
    [AtomicU32::new(i32::MIN as u32), AtomicU32::new(u32::MAX), AtomicU32::new(i32::MIN as u32), AtomicU32::new(0)];

/// Keeps the latest measurements.
pub fn measured(serving: Option<i32>, neighbour: Option<(u16, i32)>) {
    MEASURED[0].store(serving.unwrap_or(i32::MIN) as u32, Ordering::Relaxed);
    MEASURED[1].store(neighbour.map_or(u32::MAX, |n| u32::from(n.0)), Ordering::Relaxed);
    MEASURED[2].store(neighbour.map_or(i32::MIN, |n| n.1) as u32, Ordering::Relaxed);
}

/// Single measurements, before filtering, since the last look: the
/// serving cell's lowest and highest, the neighbour's lowest and highest
/// (biased by 2^31 so that unsigned min and max order them), and the
/// difference the last report was sent at.
static RAW: [AtomicU32; 5] = [
    AtomicU32::new(u32::MAX),
    AtomicU32::new(0),
    AtomicU32::new(u32::MAX),
    AtomicU32::new(0),
    AtomicU32::new(i32::MIN as u32),
];

const BIAS: u32 = 1 << 31;

/// Lowest and highest of some measurements.
pub type Span = (i32, i32);

/// Notes a single measurement of the serving cell (`serving`) or the
/// neighbour.
pub fn raw(serving: bool, level: i32) {
    let k = if serving { 0 } else { 2 };
    let v = (level as u32) ^ BIAS;
    RAW[k].fetch_min(v, Ordering::Relaxed);
    RAW[k + 1].fetch_max(v, Ordering::Relaxed);
}

/// Counts a measurement report sent, with the neighbour's lead over the
/// serving cell (filtered, quarter decibels).
pub fn reported(lead: i32) {
    MEASURED[3].fetch_add(1, Ordering::Relaxed);
    RAW[4].store(lead as u32, Ordering::Relaxed);
}

/// The ranges of single measurements since the last call, serving and
/// neighbour, and the lead of the last report.
pub fn raw_ranges() -> (Option<Span>, Option<Span>, Option<i32>) {
    let range = |k: usize| {
        let (lo, hi) = (RAW[k].swap(u32::MAX, Ordering::Relaxed), RAW[k + 1].swap(0, Ordering::Relaxed));
        (lo <= hi).then_some(((lo ^ BIAS) as i32, (hi ^ BIAS) as i32))
    };
    let lead = RAW[4].load(Ordering::Relaxed) as i32;
    (range(0), range(2), (lead != i32::MIN).then_some(lead))
}

/// The latest measurements: serving level, neighbour, its level, reports.
pub fn measurements() -> (Option<i32>, Option<(u16, i32)>, u32) {
    let serving = MEASURED[0].load(Ordering::Relaxed) as i32;
    let pci = MEASURED[1].load(Ordering::Relaxed);
    let level = MEASURED[2].load(Ordering::Relaxed) as i32;
    (
        (serving != i32::MIN).then_some(serving),
        (pci != u32::MAX).then_some((pci as u16, level)),
        MEASURED[3].load(Ordering::Relaxed),
    )
}
