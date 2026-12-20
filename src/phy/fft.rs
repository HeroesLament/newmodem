//! Transforms of 512 to [`MAX_FFT`] points in 16-bit integers.
//!
//! All stages run the same loop: take neighbouring pairs, multiply the second
//! of each by a root of unity, put the sums in the first half of the output
//! and the differences in the second. That suits vector units, which do
//! several neighbours at once. The price is one reordering of the input.
//!
//! The 512-point transform has its own tables and, on the ESP32-S3, vector
//! code. Larger ones, which only PCs have memory for, use plain loops.

use super::kernel::{self, Peak};
use super::math::{const_sin, q15};
use super::waveform::{Waveform, MAX_FFT};
use super::FFT_SIZE;
use crate::radio::Sample;

const LOG2: usize = FFT_SIZE.trailing_zeros() as usize;

/// One OFDM symbol, in time or in frequency, aligned for vector units. Room
/// for the largest transform; smaller ones use the start of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Symbol(pub [Sample; MAX_FFT]);

impl Symbol {
    /// A silent symbol.
    pub const ZERO: Self = Self([Sample::ZERO; MAX_FFT]);

    pub(crate) fn vectors_mut(&mut self) -> &mut [kernel::Lanes] {
        super::vectors_mut(&mut self.0)
    }

    pub(crate) fn vectors(&self) -> &[kernel::Lanes] {
        super::vectors(&self.0)
    }
}

/// `exp(j 2 pi k / MAX_FFT)`, times `scale`.
const fn roots(scale: f64) -> [Sample; MAX_FFT] {
    let mut t = [Sample::ZERO; MAX_FFT];
    let mut k = 0;
    while k < MAX_FFT {
        let turns = k as f64 / MAX_FFT as f64;
        t[k] = Sample::new(q15(const_sin(turns + 0.25) * scale), q15(const_sin(turns) * scale));
        k += 1;
    }
    t
}

/// `exp(j 2 pi k / 512)`.
pub(crate) const ROOTS: [Sample; FFT_SIZE] = {
    let fine = roots(1.0);
    let mut t = [Sample::ZERO; FFT_SIZE];
    let mut k = 0;
    while k < FFT_SIZE {
        t[k] = fine[k * (MAX_FFT / FFT_SIZE)];
        k += 1;
    }
    t
};
// One copy in memory, whatever the number of users.
static ROOT: [Sample; FFT_SIZE] = ROOTS;

/// `exp(j 2 pi k / 512)`, for any `k`.
pub fn root(k: i32) -> Sample {
    ROOT[k.rem_euclid(FFT_SIZE as i32) as usize]
}

/// Fraction bits of the roots in [`STAGES`], so that 1 is exact.
pub(crate) const ROOT_BITS: u32 = 14;

/// Roots for half a stage of the 512-point transform.
#[repr(C, align(16))]
pub(crate) struct Roots(pub [Sample; FFT_SIZE / 2]);

/// Roots of each stage in the order the loop needs them, last stage first.
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".data.hot")]
static STAGES: [Roots; LOG2] = {
    let mut t = [const { Roots([Sample::ZERO; FFT_SIZE / 2]) }; LOG2];
    let mut stage = 0;
    while stage < LOG2 {
        let mut i = 0;
        while i < FFT_SIZE / 2 {
            let turns = -((i >> stage << stage) as f64) / FFT_SIZE as f64;
            t[stage].0[i] = Sample::new(q15(const_sin(turns + 0.25) / 2.0), q15(const_sin(turns) / 2.0));
            i += 1;
        }
        stage += 1;
    }
    t
};

/// For each of the first 32 vectors, where in the first quarter of the output
/// its first sample goes, in bytes.
#[cfg_attr(not(all(feature = "esp32s3", target_arch = "xtensa")), allow(dead_code))]
pub(crate) struct Order(pub [u16; FFT_SIZE / 16]);

static REVERSED: Order = {
    let mut t = [0; FFT_SIZE / 16];
    let mut i = 0;
    while i < t.len() {
        t[i] = ((4 * i as u16).reverse_bits() >> (16 - LOG2)) * size_of::<Sample>() as u16;
        i += 1;
    }
    Order(t)
};

/// Turns a 512-point symbol so that subcarrier `-FIRST` comes out first.
const FIRST: usize = Waveform::NARROW.width() / 2;
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".data.hot")]
pub(crate) static TURNED: Symbol = turned(FFT_SIZE, FIRST);

/// `exp(j 2 pi first n / points) / 2` for each sample `n`.
const fn turned(points: usize, first: usize) -> Symbol {
    let mut t = [Sample::ZERO; MAX_FFT];
    let mut n = 0;
    while n < points {
        let turns = (first * n % points) as f64 / points as f64;
        t[n] = Sample::new(q15(const_sin(turns + 0.25) / 2.0), q15(const_sin(turns) / 2.0));
        n += 1;
    }
    Symbol(t)
}

/// Subcarriers of the channel of `wave`, lowest first, from a symbol that
/// starts with the first sample of `x`. All are turned by `phase`, in 512ths
/// of a turn. `x` holds at least 4 samples more than the symbol. The result
/// may be scaled down; returns the number of halvings. `scratch` is working
/// space.
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
pub fn channel(x: &[Sample], wave: Waveform, phase: i32, scratch: &mut Symbol, out: &mut Symbol) -> u32 {
    let r = root(phase);
    let turn = Sample::new(r.re >> 1, r.im >> 1);
    if narrow(wave) {
        kernel::shift(x, &TURNED, &turn, out);
        return transform(out, scratch, kernel::peak, kernel::reorder, kernel::stage) + 1;
    }
    channel_any(x, wave, turn, scratch, out)
}

/// [`channel`] for other waveforms than the narrow one, which only PCs have
/// memory for. Out of the fast memory of the ESP32-S3.
#[inline(never)]
fn channel_any(x: &[Sample], wave: Waveform, turn: Sample, scratch: &mut Symbol, out: &mut Symbol) -> u32 {
    let n = wave.fft();
    // The table goes where the working space is, until the transform needs it.
    *scratch = turned_at_run_time(n, wave.width() / 2);
    any::shift(&x[..n + 4], &scratch.0[..n], turn, &mut out.0[..n]);
    any::transform(out, scratch, n) + 1
}

/// Whether `wave` is the one of the 512-point tables. The only one a build
/// for the ESP32-S3 has memory for.
#[inline(always)]
const fn narrow(wave: Waveform) -> bool {
    MAX_FFT == FFT_SIZE || (wave.fft() == FFT_SIZE && wave.width() == Waveform::NARROW.width())
}

/// [`channel`] without vector instructions, for checking.
pub fn channel_portable(x: &[Sample], wave: Waveform, phase: i32, out: &mut Symbol) -> u32 {
    let r = root(phase);
    let turn = Sample::new(r.re >> 1, r.im >> 1);
    let n = wave.fft();
    let table = turned_at_run_time(n, wave.width() / 2);
    any::shift(&x[..n + 4], &table.0[..n], turn, &mut out.0[..n]);
    any::transform(out, &mut { Symbol::ZERO }, n) + 1
}

/// [`turned`], when the sizes are only known at run time.
fn turned_at_run_time(points: usize, first: usize) -> Symbol {
    if (points, first) == (FFT_SIZE, FIRST) {
        return TURNED;
    }
    let mut t = Symbol::ZERO;
    for (n, t) in t.0[..points].iter_mut().enumerate() {
        *t = any::half_root((first * n % points) as i64, points);
    }
    t
}

/// Time to frequency, in place, over the first `points` samples, 512 or a
/// larger power of two up to [`MAX_FFT`]. Bin `k` of the result is the
/// subcarrier at `k` times the spacing, negative ones counted from the end.
///
/// The result is scaled down only as far as needed to fit. Returns the
/// number of halvings.
pub fn forward(x: &mut Symbol, points: usize) -> u32 {
    forward_with(x, &mut { Symbol::ZERO }, points)
}

/// [`forward`] with working space from the caller.
pub(crate) fn forward_with(x: &mut Symbol, scratch: &mut Symbol, points: usize) -> u32 {
    if MAX_FFT == FFT_SIZE || points == FFT_SIZE {
        transform(x, scratch, kernel::peak, kernel::reorder, kernel::stage)
    } else {
        any::transform(x, scratch, points)
    }
}

/// [`forward`] without vector instructions. Gives the same result to the
/// bit; for checking.
pub fn forward_portable(x: &mut Symbol, points: usize) -> u32 {
    if points == FFT_SIZE {
        let k = (kernel::portable::peak, kernel::portable::reorder, kernel::portable::stage);
        transform(x, &mut { Symbol::ZERO }, k.0, k.1, k.2)
    } else {
        any::transform(x, &mut { Symbol::ZERO }, points)
    }
}

/// The 512-point [`forward`] in inline assembly and in Rust compiled to
/// vector instructions, to compare the two.
#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
pub fn forward_both_ways(x: &mut Symbol, assembly: bool) -> u32 {
    if assembly {
        forward(x, FFT_SIZE)
    } else {
        transform(x, &mut { Symbol::ZERO }, kernel::compiled::peak, kernel::reorder, kernel::compiled::stage)
    }
}

/// Frequency to time, in place; otherwise like [`forward`].
pub fn inverse(x: &mut Symbol, points: usize) -> u32 {
    // Exchanging the parts before and after turns one direction into the other.
    let exchange = |x: &mut Symbol| x.0[..points].iter_mut().for_each(|s| *s = Sample::new(s.im, s.re));
    exchange(x);
    let halvings = forward(x, points);
    exchange(x);
    halvings
}

/// Last step of a transform from frequency to time for the channel of
/// `wave`: multiplies by the turn of [`channel`] and by the root at `phase`,
/// halves `halvings` times and swaps the parts.
pub(crate) fn synthesize(x: &Symbol, wave: Waveform, phase: i32, halvings: i32, out: &mut Symbol) {
    if narrow(wave) {
        return synthesize_with(x, &TURNED, phase, halvings, out);
    }
    synthesize_any(x, wave, phase, halvings, out);
}

/// [`synthesize`] for other waveforms than the narrow one.
#[inline(never)]
fn synthesize_any(x: &Symbol, wave: Waveform, phase: i32, halvings: i32, out: &mut Symbol) {
    let n = wave.fft();
    let bits = [15, (14 + halvings) as u32];
    let (first, r) = (wave.width() / 2, root(phase));
    for (i, (out, &x)) in out.0[..n].iter_mut().zip(&x.0[..n]).enumerate() {
        let t = any::half_root((first * i % n) as i64, n);
        let v = any::mul(any::mul(x, t, bits[0]), r, bits[1]);
        *out = Sample::new(v.im, v.re);
    }
}

/// [`synthesize`] for 512 points with any `table`, which has 14 fraction bits.
pub(crate) fn synthesize_with(x: &Symbol, table: &Symbol, phase: i32, halvings: i32, out: &mut Symbol) {
    // The table takes one, so that no product can overflow.
    let bits = [15, (14 + halvings) as u32];
    kernel::turn(x, table, &root(phase), bits, out);
    kernel::swap(out);
}

#[inline(always)]
fn transform(
    x: &mut Symbol,
    other: &mut Symbol,
    peak: impl Fn(&Symbol) -> Peak,
    reorder: impl Fn(&Symbol, &Order, &mut Symbol),
    stage: impl Fn(&Symbol, &mut Symbol, &Roots, u32) -> Peak,
) -> u32 {
    reorder(x, &REVERSED, other);
    let mut halvings = 0;
    let mut largest = peak(x);
    for (i, roots) in STAGES.iter().rev().enumerate() {
        halvings += growth(largest);
        // The number of stages is odd, so the last one ends in `x`.
        largest =
            if i % 2 == 0 { stage(other, x, roots, growth(largest)) } else { stage(x, other, roots, growth(largest)) };
    }
    halvings
}

/// How far to scale a stage down: one grows a part by at most 1 + sqrt(2).
fn growth(largest: Peak) -> u32 {
    match largest.0 {
        0..=13_500 => 0,
        13_501..=27_000 => 1,
        _ => 2,
    }
}

const _: () = assert!(LOG2 % 2 == 1);

/// The transform for any size, in plain loops. Gives the same result to the
/// bit as the 512-point one at that size.
mod any {
    use super::{growth, Peak, Symbol, MAX_FFT, ROOT_BITS};
    use crate::radio::Sample;

    /// `exp(j 2 pi k / MAX_FFT) / 2`.
    static HALF: [Sample; MAX_FFT] = super::roots(0.5);

    /// `exp(j 2 pi k / points) / 2`, for any `k`.
    pub(super) fn half_root(k: i64, points: usize) -> Sample {
        HALF[k.rem_euclid(points as i64) as usize * (MAX_FFT / points)]
    }

    pub(super) fn mul(a: Sample, b: Sample, bits: u32) -> Sample {
        let (ar, ai, br, bi) = (a.re as i32, a.im as i32, b.re as i32, b.im as i32);
        Sample::new(((ar * br - ai * bi) >> bits) as i16, ((ar * bi + ai * br) >> bits) as i16)
    }

    fn larger(p: u16, s: Sample) -> u16 {
        p.max(s.re.unsigned_abs()).max(s.im.unsigned_abs())
    }

    /// As [`crate::phy::kernel::portable::shift`].
    pub(super) fn shift(x: &[Sample], table: &[Sample], turn: Sample, out: &mut [Sample]) {
        for ((out, &x), &w) in out.iter_mut().zip(x).zip(table) {
            *out = mul(mul(x, w, ROOT_BITS + 1), turn, ROOT_BITS);
        }
    }

    /// Bit reversal of `log2` bits.
    fn reversed(i: usize, log2: u32) -> usize {
        i.reverse_bits() >> (usize::BITS - log2)
    }

    /// One stage, as the 512-point one: `stage` counts from the first.
    fn stage(x: &[Sample], y: &mut [Sample], stage: u32, shift: u32) -> Peak {
        let n = x.len();
        let shift = ROOT_BITS + shift;
        let mut peak = 0;
        let (sums, differences) = y.split_at_mut(n / 2);
        for (i, ((pair, sum), difference)) in x.chunks_exact(2).zip(sums).zip(differences).enumerate() {
            // The root at minus `i` with its low bits cleared, halved.
            let w = half_root(-(((i >> stage) << stage) as i64), n);
            let (a, b) = (pair[0], pair[1]);
            let halve = |v: i16| ((v as i32) << ROOT_BITS >> shift) as i16;
            let (p_re, p_im) = (halve(a.re), halve(a.im));
            let (br, bi, wr, wi) = (b.re as i32, b.im as i32, w.re as i32, w.im as i32);
            let q_re = ((br * wr - bi * wi) >> shift) as i16;
            let q_im = ((br * wi + bi * wr) >> shift) as i16;
            *sum = Sample::new(p_re.saturating_add(q_re), p_im.saturating_add(q_im));
            *difference = Sample::new(p_re.saturating_sub(q_re), p_im.saturating_sub(q_im));
            peak = larger(larger(peak, *sum), *difference);
        }
        Peak(peak)
    }

    /// Time to frequency over the first `n` samples of `x`.
    pub(super) fn transform(x: &mut Symbol, other: &mut Symbol, n: usize) -> u32 {
        assert!(n.is_power_of_two() && (512..=MAX_FFT).contains(&n), "no transform of {n} points");
        let log2 = n.trailing_zeros();
        let (x, other) = (&mut x.0[..n], &mut other.0[..n]);
        for (i, &s) in x.iter().enumerate() {
            other[reversed(i, log2)] = s;
        }
        let mut largest = Peak(x.iter().fold(0, |p, &s| larger(p, s)));
        let mut halvings = 0;
        for i in 0..log2 {
            let (s, shift) = (log2 - 1 - i, growth(largest));
            halvings += shift;
            largest = if i % 2 == 0 { stage(other, x, s, shift) } else { stage(x, other, s, shift) };
        }
        if log2 % 2 == 0 {
            x.copy_from_slice(other);
        }
        halvings
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn noise(seed: u32, peak: i32) -> Symbol {
        let mut s = seed;
        let mut next = || {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            ((s >> 16) as i32 % (2 * peak + 1) - peak) as i16
        };
        Symbol(core::array::from_fn(|_| Sample::new(next(), next())))
    }

    fn check(x: Symbol, n: usize, inverse: bool) {
        let mut y = x;
        let gain = 1.0 / (1u32 << if inverse { super::inverse(&mut y, n) } else { forward(&mut y, n) }) as f64;
        let sign = if inverse { 1.0 } else { -1.0 };
        let (mut signal, mut error) = (0.0, 0.0);
        for (k, got) in y.0[..n].iter().enumerate() {
            let (mut re, mut im) = (0.0, 0.0);
            for (t, s) in x.0[..n].iter().enumerate() {
                let a = sign * core::f64::consts::TAU * ((t * k) % n) as f64 / n as f64;
                re += s.re as f64 * a.cos() - s.im as f64 * a.sin();
                im += s.re as f64 * a.sin() + s.im as f64 * a.cos();
            }
            signal += (re * gain).powi(2) + (im * gain).powi(2);
            error += (got.re as f64 - re * gain).powi(2) + (got.im as f64 - im * gain).powi(2);
        }
        let snr = 10.0 * (signal / error).log10();
        assert!(snr > 50.0, "only {snr:.1} dB at {n} points");
    }

    #[test]
    fn matches_the_definition_at_any_level() {
        for peak in [300, 3_000, 32_767] {
            check(noise(peak as u32, peak), FFT_SIZE, false);
            check(noise(peak as u32 + 1, peak), FFT_SIZE, true);
        }
    }

    #[test]
    fn larger_transforms_match_the_definition() {
        let mut n = 2 * FFT_SIZE;
        while n <= MAX_FFT {
            for peak in [300, 32_767] {
                check(noise(peak as u32, peak), n, false);
                check(noise(peak as u32 + 7, peak), n, true);
            }
            n *= 2;
        }
    }

    #[test]
    fn plain_loops_give_the_512_point_result_to_the_bit() {
        for seed in 0..8 {
            let x = noise(seed, [300, 3_000, 32_767][seed as usize % 3]);
            let (mut a, mut b) = (x, x);
            let ha = forward_portable(&mut a, FFT_SIZE);
            let hb = any::transform(&mut b, &mut { Symbol::ZERO }, FFT_SIZE);
            assert_eq!((ha, &a.0[..FFT_SIZE]), (hb, &b.0[..FFT_SIZE]));
        }
        if MAX_FFT > FFT_SIZE {
            let wide = turned_at_run_time(2 * FFT_SIZE, 1);
            assert_eq!(wide.0[2], TURNED_ONE.0[1], "the tables agree");
        }
    }

    static TURNED_ONE: Symbol = turned(FFT_SIZE, 1);

    #[test]
    fn full_scale_tone_does_not_overflow() {
        check(Symbol([Sample::new(i16::MIN, i16::MIN); MAX_FFT]), FFT_SIZE, false);
        check(Symbol(core::array::from_fn(|n| root(37 * n as i32))), FFT_SIZE, false);
    }
}
