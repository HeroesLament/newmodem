//! Finds a cell and its timing in a recording.

use super::fft::{self, root, Symbol};
use super::kernel::{self, Lanes, LANES};
use super::math::{angle, const_sin, mul_conj, q15, rotate};
use super::pbch::{self, Broadcast};
use super::ssb::{self, Sss, SYNC_FIRST, SYNC_LEN, WIDTH};
use super::{parts, Pci, CP, CP_LONG, EARLY, FFT_SIZE, FRAME, SAMPLE_RATE_HZ, SUBCARRIER_HZ};
use crate::radio::{Radio, Sample, SampleTime, MAX_BURST};

/// Samples from one symbol of the block to the next.
const STEP: usize = FFT_SIZE + CP;
/// Samples a recording must hold around a block to be of use.
const BLOCK_LEN: usize = ssb::SYMBOLS * STEP;
/// The first search runs at a quarter of the sample rate, which is all the
/// synchronisation signals fill.
const DECIMATION: usize = 4;
const SHORT: usize = FFT_SIZE / DECIMATION;
const TAPS: usize = 32;
/// A cell may send its block as rarely as every 20 ms.
const PERIOD: usize = 2 * FRAME;

/// A cell that was found, with its broadcast message decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cell {
    /// Identity of the cell.
    pub pci: Pci,
    /// What the cell broadcasts.
    pub broadcast: Broadcast,
    /// Number of the block in its half frame, 0 to 3.
    pub ssb_index: u8,
    /// Start of the frame that held the block, in samples from the start of
    /// the recording. Negative if the frame began before it.
    pub frame_start: i32,
    /// How much higher the cell is than the radio's tuning, in hertz.
    pub frequency_offset_hz: i32,
    /// How clearly the primary signal stood out, 0 to 1000.
    pub quality: u16,
}

/// One synchronisation block as received: subcarriers of four symbols.
pub(crate) struct Block {
    pub symbols: [[Sample; WIDTH]; ssb::SYMBOLS],
    /// Times each symbol was halved on the way.
    pub halvings: [u32; ssb::SYMBOLS],
}

/// Cell search, with its tables and working memory (about 24 KB). Meant to
/// live in a `static` or on the heap of the host.
pub struct Search {
    ssb_offset: i16,
    /// Primary signals in time, at the low rate.
    replicas: [Replica; 3],
    sss: Sss,
    low: [Sample; MAX_BURST / DECIMATION],
}

#[derive(Clone, Copy, Default)]
struct Peak {
    at: usize,
    nid2: u16,
    quality: u16,
}

impl Search {
    /// Prepares a search. `ssb_offset` is the distance from the centre of the
    /// channel to the centre of the synchronisation block, in subcarriers.
    pub fn new(ssb_offset: i16) -> Self {
        let mut s = Self::empty();
        s.prepare(ssb_offset);
        s
    }

    /// Memory for a search, for where there is no room to move one around. Has
    /// to be [prepared](Self::prepare).
    pub const fn empty() -> Self {
        Self {
            ssb_offset: 0,
            replicas: [const { Replica::EMPTY }; 3],
            sss: Sss::EMPTY,
            low: [Sample::ZERO; MAX_BURST / DECIMATION],
        }
    }

    /// Prepares a search in place. See [`new`](Self::new).
    pub fn prepare(&mut self, ssb_offset: i16) {
        self.ssb_offset = ssb_offset;
        for (nid2, replica) in self.replicas.iter_mut().enumerate() {
            *replica = Replica::new(nid2 as u16);
        }
        self.sss = Sss::new();
    }

    /// Records with `radio` until a cell is found or every possible position
    /// of its block has been looked at `tries` times, as something else on the
    /// air may cover it. `burst` holds the recordings and
    /// decides how long each one is. Also returns when the recording with the
    /// cell in it started.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    ///
    /// # Panics
    /// If `burst` is too short for a block, or longer than [`MAX_BURST`].
    pub fn run<R: Radio>(
        &mut self,
        radio: &mut R,
        burst: &mut [Sample],
        tries: usize,
    ) -> Result<Option<(SampleTime, Cell)>, R::Error> {
        // Each recording covers a new part of the period, plus one block so
        // that none is cut in two.
        let fresh = burst.len().checked_sub(BLOCK_LEN).filter(|&n| n > 0).expect("burst too short");
        let mut covered = 0;
        let mut at = radio.now() + LEAD;
        while covered < tries * PERIOD {
            radio.receive(at, burst)?;
            if let Some(cell) = self.in_recording(burst) {
                return Ok(Some((at, cell)));
            }
            covered += fresh;
            // The same place in a later period, so there is time to compute.
            let mut next = at + (PERIOD + fresh) as u64;
            while next < radio.now() + LEAD {
                next = next + PERIOD as u64;
            }
            at = next;
        }
        Ok(None)
    }

    /// Measures the frequency offset and the timing of a `cell` that was found
    /// in a recording started at `at` again in later blocks, and puts the
    /// middle values into it. One block alone can be off by hundreds of hertz,
    /// and some samples.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    ///
    /// # Panics
    /// If `burst` is too short for a block with some room.
    pub fn settle<R: Radio>(
        &mut self,
        radio: &mut R,
        burst: &mut [Sample],
        at: SampleTime,
        cell: &mut Cell,
    ) -> Result<(), R::Error> {
        let burst = &mut burst[..BLOCK_LEN + 2 * ROOM];
        // The half frame whose block lies in a recording.
        let place = [false, true].map(|second_half| {
            let position = ssb::Position { index: cell.ssb_index, second_half };
            cell.frame_start as i64 + symbol_start(position.first_symbol()) as i64 - CP as i64
        });
        let place = if place[0] >= -(CP as i64) { place[0] } else { place[1] };
        let block = at.0 as i64 + place - ROOM as i64;
        let mut offsets = [cell.frequency_offset_hz; MEASURED];
        let mut starts = [0; MEASURED];
        let mut count = 1;
        for period in 1..3 * MEASURED {
            let start = SampleTime((block + (period * PERIOD) as i64).max(0) as u64);
            if count == MEASURED {
                break;
            }
            if start < radio.now() + LEAD {
                continue;
            }
            radio.receive(start, burst)?;
            if let Some(again) = self.in_recording(burst).filter(|c| c.pci == cell.pci) {
                offsets[count] = again.frequency_offset_hz;
                // Where the frame starts now, and where it should.
                let frames = (period * PERIOD) as i64;
                let drift = start.0 as i64 + again.frame_start as i64 - at.0 as i64 - cell.frame_start as i64 - frames;
                // The same block may count for the other half of the frame.
                starts[count] = (drift + HALF / 2).rem_euclid(HALF) as i32 - HALF as i32 / 2;
                count += 1;
            }
        }
        cell.frequency_offset_hz = middle(&mut offsets[..count]);
        cell.frame_start += middle(&mut starts[..count]);
        Ok(())
    }

    /// Looks for a cell in one recording.
    ///
    /// # Panics
    /// If `recording` is longer than [`MAX_BURST`].
    pub fn in_recording(&mut self, recording: &[Sample]) -> Option<Cell> {
        if recording.len() < BLOCK_LEN {
            return None;
        }
        let peak = self.coarse(recording, None, MIN_QUALITY)?;
        let (start, turn_per_sample) = self.refine(recording, peak)?;
        let block = self.block(recording, start, turn_per_sample)?;
        let pci = self.identify(&block, peak.nid2);
        let (broadcast, position) = pbch::decode(&block, pci)?;
        Some(Cell {
            pci,
            broadcast,
            ssb_index: position.index,
            frame_start: start as i32 - symbol_start(position.first_symbol()) as i32,
            frequency_offset_hz: ((turn_per_sample as i64 * SAMPLE_RATE_HZ as i64) >> 32) as i32,
            quality: peak.quality,
        })
    }

    /// Only the primary signal of `nid2` in `recording`: where it starts (after
    /// its cyclic prefix), the frequency offset in hertz, and its quality.
    /// For timing cells whose blocks lie on top of each other, where the
    /// strongest one hides the others from [`in_recording`](Self::in_recording)
    /// and their broadcast channels cannot be decoded.
    ///
    /// # Panics
    /// If `recording` is longer than [`MAX_BURST`].
    ///
    /// Quality is the signal's share of the energy in the window, in
    /// thousandths, so a cell under a stronger one on the same symbols scores
    /// low however clean it is: `min_quality` (the usual search takes 250)
    /// can be set lower for that.
    pub fn primary(&mut self, recording: &[Sample], nid2: u16, min_quality: u16) -> Option<(usize, i32, u16)> {
        if recording.len() < BLOCK_LEN {
            return None;
        }
        let peak = self.coarse(recording, Some(nid2), min_quality)?;
        let (start, turn_per_sample) = self.refine(recording, peak)?;
        let hz = ((turn_per_sample as i64 * SAMPLE_RATE_HZ as i64) >> 32) as i32;
        Some((start, hz, peak.quality))
    }

    // The steps are functions of their own, so that their memory does not add up
    // on the stack.

    /// Finds the strongest primary signal, to within a few samples; with
    /// `only`, the strongest of that one.
    #[inline(never)]
    fn coarse(&mut self, recording: &[Sample], only: Option<u16>, min_quality: u16) -> Option<Peak> {
        let low = &mut self.low[..(recording.len() - TAPS) / DECIMATION];
        decimate(recording, self.ssb_offset, low);
        // 11 bits and a sign: 128 products of 23 bits stay within 32.
        let peak = low.iter().map(|s| s.re.unsigned_abs().max(s.im.unsigned_abs())).max()?;
        let shift = (16 - peak.leading_zeros()).saturating_sub(11);
        let mut energy = 0u32;
        let power = |s: Sample| (s.re as i32 * s.re as i32 + s.im as i32 * s.im as i32) as u32;
        for s in low.iter_mut() {
            *s = Sample::new(s.re >> shift, s.im >> shift);
        }
        for s in &low[..SHORT] {
            energy += power(*s);
        }
        let reference = self.replicas[0].energy;

        // Strength over energy is compared without dividing: only the rare
        // new best gets its quality worked out.
        let mut best = Peak { quality: min_quality.max(1) - 1, ..Peak::default() };
        // The correlation may read a little past its window.
        for at in 0..low.len() - SHORT - LANES / 2 {
            let window = parts(&low[at..at + SHORT + LANES / 2]);
            let full = (energy as u64 * reference as u64) >> 10;
            for (nid2, replica) in self.replicas.iter().enumerate() {
                if only.is_some_and(|o| o as usize != nid2) {
                    continue;
                }
                let found = (replica.strength(window) >> 10) * 1000;
                if full > 0 && found >= full * (best.quality as u64 + 1) {
                    let quality = (found / full).min(1000) as u16;
                    best = Peak { at: at * DECIMATION, nid2: nid2 as u16, quality };
                }
            }
            energy = energy + power(low[at + SHORT]) - power(low[at]);
        }
        (best.quality >= min_quality).then_some(best)
    }

    /// Finds the exact sample at which the primary signal starts, after its
    /// cyclic prefix, and the frequency offset in turns per sample (32
    /// fraction bits).
    #[inline(never)]
    fn refine(&self, recording: &[Sample], peak: Peak) -> Option<(usize, i32)> {
        let replica = pss_in_time(peak.nid2, self.ssb_offset);
        // The filter looks ahead by up to its own length.
        let range = peak.at..(peak.at + TAPS).min(recording.len().checked_sub(FFT_SIZE)?);
        let (mut best, mut result) = (0, None);
        for start in range {
            let window = &recording[start..start + FFT_SIZE];
            let (a, b) = halves(window, &replica);
            let power = |c: (i64, i64)| (c.0 >> 8).pow(2) + (c.1 >> 8).pow(2);
            let found = power(a) + power(b);
            if found > best {
                best = found;
                // The second half turned against the first by 256 samples' worth.
                let (ar, ai, br, bi) = (a.0 >> 8, a.1 >> 8, b.0 >> 8, b.1 >> 8);
                let turned = angle(br * ar + bi * ai, bi * ar - br * ai);
                result = Some((start, turned / (FFT_SIZE as i32 / 2)));
            }
        }
        result
    }

    /// Turns the four symbols of the block into subcarriers.
    #[inline(never)]
    fn block(&self, recording: &[Sample], start: usize, turn_per_sample: i32) -> Option<Block> {
        let first = start.checked_sub(EARLY)?;
        let used = recording.get(first..first + (ssb::SYMBOLS - 1) * STEP + FFT_SIZE)?;
        let mut block = Block { symbols: [[Sample::ZERO; WIDTH]; ssb::SYMBOLS], halvings: [0; ssb::SYMBOLS] };
        for (l, (out, halvings)) in block.symbols.iter_mut().zip(&mut block.halvings).enumerate() {
            let mut x = Symbol::ZERO;
            for (n, (x, &s)) in x.0[..FFT_SIZE].iter_mut().zip(&used[l * STEP..]).enumerate() {
                let turn = turn_per_sample.wrapping_mul((l * STEP + n) as i32);
                *x = rotate(s, root(-((turn as u32 >> 23) as i32)));
            }
            *halvings = fft::forward(&mut x, FFT_SIZE);
            for (k, out) in out.iter_mut().enumerate() {
                *out = x.0[bin(k as i32 - WIDTH as i32 / 2 + self.ssb_offset as i32)];
            }
        }
        Some(block)
    }

    /// Picks the cell whose secondary signal fits best, with the primary
    /// signal as the reference.
    #[inline(never)]
    fn identify(&self, block: &Block, nid2: u16) -> Pci {
        let pss = ssb::pss(nid2);
        let mut seen = [(0i64, 0i64); SYNC_LEN];
        for (n, seen) in seen.iter_mut().enumerate() {
            let k = SYNC_FIRST + n;
            let p = mul_conj(block.symbols[ssb::SSS_SYMBOL][k], block.symbols[ssb::PSS_SYMBOL][k]);
            let sign = pss[n] as i64;
            *seen = ((p.re >> 8) as i64 * sign, (p.im >> 8) as i64 * sign);
        }
        let fit = |&pci: &Pci| {
            let (mut re, mut im) = (0i64, 0i64);
            for (s, &(a, b)) in self.sss.sequence(pci).zip(&seen) {
                re += a * s as i64;
                im += b * s as i64;
            }
            re * re + im * im
        };
        (0..336).map(|nid1| Pci::from_sync(nid1, nid2)).max_by_key(fit).expect("there are 336")
    }
}

/// Samples in half a frame.
const HALF: i64 = FRAME as i64 / 2;

/// The mean of the middle half of `values`.
fn middle(values: &mut [i32]) -> i32 {
    values.sort_unstable();
    let quarter = values.len() / 4;
    let middle = &values[quarter..values.len() - quarter];
    middle.iter().sum::<i32>() / middle.len() as i32
}

/// Time left between asking for a recording and its start.
const LEAD: u64 = 1_000;
/// Blocks measured before the frequency is trusted.
const MEASURED: usize = 12;
/// Samples recorded before and after a block.
const ROOM: usize = 64;
/// Weakest primary signal worth a closer look, out of 1000.
const MIN_QUALITY: u16 = 250;

/// Samples from the start of a frame to the body of one of its symbols.
fn symbol_start(symbol: usize) -> usize {
    (symbol + 1) * CP + (symbol / 7 + 1) * (CP_LONG - CP) + symbol * FFT_SIZE
}

/// Index in the transform of the subcarrier `k` steps from the centre.
fn bin(k: i32) -> usize {
    k.rem_euclid(FFT_SIZE as i32) as usize
}

/// The primary signal in time, at the full rate.
fn pss_in_time(nid2: u16, offset: i16) -> [Sample; FFT_SIZE] {
    let mut x = Symbol::ZERO;
    for (n, sign) in ssb::pss(nid2).into_iter().enumerate() {
        let k = (SYNC_FIRST + n) as i32 - WIDTH as i32 / 2 + offset as i32;
        x.0[bin(k)].re = 1000 * sign as i16;
    }
    fft::inverse(&mut x, FFT_SIZE);
    *x.0.first_chunk().expect("a symbol holds 512 samples")
}

/// Moves the synchronisation block to the centre and keeps one sample in
/// four.
fn decimate(x: &[Sample], offset: i16, out: &mut [Sample]) {
    const BLOCK: usize = 128;
    const KEEP: usize = TAPS - DECIMATION;
    // Samples already moved: the end of the last block, then the new one.
    let mut moved = [Sample::ZERO; KEEP + BLOCK];
    let shift = |(n, &s): (usize, &Sample)| rotate(s, root(-((n % FFT_SIZE) as i32) * offset as i32));
    let mut input = x.iter().enumerate().map(shift);
    for slot in &mut moved[..KEEP] {
        *slot = input.next().unwrap_or_default();
    }
    for out in out.chunks_mut(BLOCK / DECIMATION) {
        for slot in &mut moved[KEEP..] {
            *slot = input.next().unwrap_or_default();
        }
        for (out, window) in out.iter_mut().zip(moved.windows(TAPS).step_by(DECIMATION)) {
            let (mut re, mut im) = (0i32, 0i32);
            for (s, &tap) in window.iter().zip(&LOW_PASS) {
                re += s.re as i32 * tap as i32;
                im += s.im as i32 * tap as i32;
            }
            *out = Sample::new((re >> 15) as i16, (im >> 15) as i16);
        }
        moved.copy_within(BLOCK.., 0);
    }
}

/// Low-pass filter for a quarter of the band: a windowed sinc, with a gain
/// of one half to keep the sums within 32 bits.
static LOW_PASS: [i16; TAPS] = {
    let mut taps = [0; TAPS];
    let mut n = 0;
    while n < TAPS {
        let t = n as f64 - (TAPS - 1) as f64 / 2.0;
        // Never 0, as the number of taps is even.
        let x = t / DECIMATION as f64;
        let sinc = const_sin(x / 2.0) / (core::f64::consts::PI * x);
        let window = 0.54 + 0.46 * const_sin(t / TAPS as f64 + 0.25);
        taps[n] = q15(0.5 * sinc * window / DECIMATION as f64);
        n += 1;
    }
    taps
};

/// Correlation of each half, as complex numbers.
fn halves(x: &[Sample], replica: &[Sample]) -> ((i64, i64), (i64, i64)) {
    let part = |x: &[Sample], r: &[Sample]| {
        x.iter().zip(r).fold((0i64, 0i64), |(re, im), (&x, &r)| {
            let p = mul_conj(x, r);
            (re + p.re as i64, im + p.im as i64)
        })
    };
    let half = replica.len() / 2;
    (part(&x[..half], &replica[..half]), part(&x[half..], &replica[half..]))
}

/// A primary signal in time, at the low rate and with 11 bits, so that a
/// correlation fits in 32. Laid out for real products: the correlation of `x`
/// with it has `x * re` for its real and `x * im` for its imaginary part.
struct Replica {
    re: [Lanes; 2 * SHORT / LANES],
    im: [Lanes; 2 * SHORT / LANES],
    energy: u32,
}

impl Replica {
    const EMPTY: Self =
        Self { re: [Lanes([0; LANES]); 2 * SHORT / LANES], im: [Lanes([0; LANES]); 2 * SHORT / LANES], energy: 0 };

    fn new(nid2: u16) -> Self {
        let full = pss_in_time(nid2, 0);
        let sample = |i: usize| {
            let s = full[i * DECIMATION];
            (s.re >> 5, s.im >> 5)
        };
        let lanes = |f: &dyn Fn((i16, i16)) -> [i16; 2]| {
            core::array::from_fn(|v| Lanes(core::array::from_fn(|i| f(sample((v * LANES + i) / 2))[i % 2])))
        };
        let energy = (0..SHORT).map(sample).map(|(a, b)| (a as i32 * a as i32 + b as i32 * b as i32) as u32).sum();
        Self { re: lanes(&|(re, im)| [re, im]), im: lanes(&|(re, im)| [-im, re]), energy }
    }

    /// Squared correlation, the two halves apart so that a frequency offset
    /// does not cancel it. `x` holds 11 bits and a sign.
    fn strength(&self, x: &[i16]) -> u64 {
        let half = self.re.len() / 2;
        let part = |from: usize| {
            let x = &x[from * LANES..];
            let re = kernel::correlate(x, &self.re[from..from + half], 0) as i64;
            let im = kernel::correlate(x, &self.im[from..from + half], 0) as i64;
            (re * re + im * im) as u64
        };
        2 * (part(0) + part(half))
    }
}

const _: () = assert!(SAMPLE_RATE_HZ / SUBCARRIER_HZ == FFT_SIZE as u32);

#[cfg(test)]
mod tests {
    use super::super::pbch::{DmrsPosition, Mib, Spacing};
    use super::super::testgen::{self, Scene};
    use super::*;

    fn broadcast(frame: u16) -> Broadcast {
        Broadcast {
            frame,
            mib: Mib {
                common_spacing: Spacing::Khz15,
                ssb_subcarrier_offset: 6,
                dmrs_position: DmrsPosition::Symbol2,
                sib1_config: 0x5a,
                barred: false,
                reselection_allowed: true,
            },
        }
    }

    fn scene() -> Scene {
        Scene {
            pci: Pci::new(1).unwrap(),
            broadcast: broadcast(517),
            position: ssb::Position { index: 0, second_half: false },
            ssb_offset: -10,
            start: 3_333,
            offset_hz: 0.0,
            snr_db: 30.0,
            level: 2_000.0,
            seed: 1,
        }
    }

    fn check(scene: &Scene) -> Cell {
        let recording = testgen::recording(scene, MAX_BURST);
        let cell = Search::new(scene.ssb_offset).in_recording(&recording);
        let cell = cell.unwrap_or_else(|| panic!("not found: {scene:?}"));
        assert_eq!((cell.pci, cell.broadcast), (scene.pci, scene.broadcast), "{scene:?}");
        let start = scene.start as i32 - symbol_start(scene.position.first_symbol()) as i32;
        assert!((cell.frame_start - start).abs() <= 1, "{scene:?}: {cell:?}, want {start}");
        let allowed = if scene.snr_db < 10.0 { 2_000.0 } else { 400.0 };
        assert!((cell.frequency_offset_hz as f64 - scene.offset_hz).abs() < allowed, "{scene:?}: {cell:?}");
        cell
    }

    #[test]
    fn finds_every_kind_of_cell() {
        for (i, id) in [0, 1, 2, 335, 336, 500, 1005, 1006, 1007].into_iter().enumerate() {
            let position = ssb::Position::all().nth(i % 8).unwrap();
            let pci = Pci::new(id).unwrap();
            let frame = (i * 123 % 1024) as u16;
            let start = 100 + i * 1_777;
            check(&Scene { pci, position, broadcast: broadcast(frame), start, ..scene() });
        }
    }

    #[test]
    fn copes_with_level_frequency_and_noise() {
        for level in [20.0, 300.0, 9_000.0] {
            check(&Scene { level, ..scene() });
        }
        for offset_hz in [-5_000.0, -700.0, 2_500.0, 5_000.0] {
            check(&Scene { offset_hz, snr_db: 10.0, ..scene() });
        }
        for seed in 0..10 {
            check(&Scene { snr_db: 0.0, seed, ..scene() });
        }
    }

    #[test]
    fn reports_nothing_in_noise_or_silence() {
        let mut search = Search::new(-10);
        assert_eq!(search.in_recording(&[Sample::ZERO; MAX_BURST]), None);
        for seed in 0..5 {
            let noise = Scene { snr_db: -60.0, level: 2.0, seed, ..scene() };
            assert_eq!(search.in_recording(&testgen::recording(&noise, MAX_BURST)), None);
        }
    }
}
