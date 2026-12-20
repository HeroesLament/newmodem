//! 512-point transform in 16-bit integers.
//!
//! All nine stages run the same loop: take neighbouring pairs, multiply the
//! second of each by a root of unity, put the sums in the first half of the
//! output and the differences in the second. That suits vector units, which do
//! several neighbours at once. The price is one reordering of the input.

use super::kernel::{self, Peak};
use super::math::{const_sin, q15};
use super::FFT_SIZE;
use crate::radio::Sample;

const LOG2: usize = FFT_SIZE.trailing_zeros() as usize;

/// One OFDM symbol, in time or in frequency, aligned for vector units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Symbol(pub [Sample; FFT_SIZE]);

impl Symbol {
    /// A silent symbol.
    pub const ZERO: Self = Self([Sample::ZERO; FFT_SIZE]);

    pub(crate) fn vectors_mut(&mut self) -> &mut [kernel::Lanes] {
        super::vectors_mut(&mut self.0)
    }

    pub(crate) fn vectors(&self) -> &[kernel::Lanes] {
        super::vectors(&self.0)
    }
}

/// `exp(j 2 pi k / 512)`.
pub(crate) const ROOTS: [Sample; FFT_SIZE] = {
    let mut t = [Sample::ZERO; FFT_SIZE];
    let mut k = 0;
    while k < FFT_SIZE {
        let turns = k as f64 / FFT_SIZE as f64;
        t[k] = Sample::new(q15(const_sin(turns + 0.25)), q15(const_sin(turns)));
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

/// Roots for half a stage.
#[repr(C, align(16))]
pub(crate) struct Roots(pub [Sample; FFT_SIZE / 2]);

/// Roots of each stage in the order the loop needs them, last stage first.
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

/// Turns a symbol so that subcarrier `-FIRST` comes out first.
const FIRST: usize = super::grid::WIDTH / 2;
pub(crate) static TURNED: Symbol = {
    let mut t = [Sample::ZERO; FFT_SIZE];
    let mut n = 0;
    while n < FFT_SIZE {
        let turns = (FIRST * n % FFT_SIZE) as f64 / FFT_SIZE as f64;
        t[n] = Sample::new(q15(const_sin(turns + 0.25) / 2.0), q15(const_sin(turns) / 2.0));
        n += 1;
    }
    Symbol(t)
};

/// Subcarriers of the channel, lowest first, from a symbol that starts with
/// the first sample of `x`. All are turned by `phase`, in 512ths of a turn.
/// `x` holds at least 4 samples more than the symbol. The result may be scaled
/// down; returns the number of halvings. `scratch` is working space.
pub fn channel(x: &[Sample], phase: i32, scratch: &mut Symbol, out: &mut Symbol) -> u32 {
    let r = root(phase);
    let turn = Sample::new(r.re >> 1, r.im >> 1);
    kernel::shift(x, &TURNED, &turn, out);
    transform(out, scratch, kernel::peak, kernel::reorder, kernel::stage) + 1
}

/// [`channel`] without vector instructions, for checking.
pub fn channel_portable(x: &[Sample], phase: i32, out: &mut Symbol) -> u32 {
    let r = root(phase);
    let turn = Sample::new(r.re >> 1, r.im >> 1);
    kernel::portable::shift(x, &TURNED, &turn, out);
    forward_portable(out) + 1
}

/// Time to frequency, in place. Bin `k` of the result is the subcarrier at
/// `k` times the spacing, negative ones counted from the end.
///
/// The result is scaled down only as far as needed to fit. Returns the
/// number of halvings.
pub fn forward(x: &mut Symbol) -> u32 {
    transform(x, &mut { Symbol::ZERO }, kernel::peak, kernel::reorder, kernel::stage)
}

/// [`forward`] with working space from the caller.
pub(crate) fn forward_with(x: &mut Symbol, scratch: &mut Symbol) -> u32 {
    transform(x, scratch, kernel::peak, kernel::reorder, kernel::stage)
}

/// [`forward`] without vector instructions. Gives the same result to the
/// bit; for checking.
pub fn forward_portable(x: &mut Symbol) -> u32 {
    let k = (kernel::portable::peak, kernel::portable::reorder, kernel::portable::stage);
    transform(x, &mut { Symbol::ZERO }, k.0, k.1, k.2)
}

/// [`forward`] in inline assembly and in Rust compiled to vector
/// instructions, to compare the two.
#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
pub fn forward_both_ways(x: &mut Symbol, assembly: bool) -> u32 {
    if assembly {
        forward(x)
    } else {
        transform(x, &mut { Symbol::ZERO }, kernel::compiled::peak, kernel::reorder, kernel::compiled::stage)
    }
}

/// Frequency to time, in place; otherwise like [`forward`].
pub fn inverse(x: &mut Symbol) -> u32 {
    // Exchanging the parts before and after turns one direction into the other.
    let exchange = |x: &mut Symbol| x.0.iter_mut().for_each(|s| *s = Sample::new(s.im, s.re));
    exchange(x);
    let halvings = forward(x);
    exchange(x);
    halvings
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
        // A stage grows a part by at most 1 + sqrt(2).
        let shift = match largest.0 {
            0..=13_500 => 0,
            13_501..=27_000 => 1,
            _ => 2,
        };
        halvings += shift;
        // The number of stages is odd, so the last one ends in `x`.
        largest = if i % 2 == 0 { stage(other, x, roots, shift) } else { stage(x, other, roots, shift) };
    }
    halvings
}

const _: () = assert!(LOG2 % 2 == 1);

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

    fn check(x: Symbol, inverse: bool) {
        let mut y = x;
        let gain = 1.0 / (1u32 << if inverse { super::inverse(&mut y) } else { forward(&mut y) }) as f64;
        let sign = if inverse { 1.0 } else { -1.0 };
        let (mut signal, mut error) = (0.0, 0.0);
        for (k, got) in y.0.iter().enumerate() {
            let (mut re, mut im) = (0.0, 0.0);
            for (n, s) in x.0.iter().enumerate() {
                let a = sign * core::f64::consts::TAU * ((n * k) % FFT_SIZE) as f64 / FFT_SIZE as f64;
                re += s.re as f64 * a.cos() - s.im as f64 * a.sin();
                im += s.re as f64 * a.sin() + s.im as f64 * a.cos();
            }
            signal += (re * gain).powi(2) + (im * gain).powi(2);
            error += (got.re as f64 - re * gain).powi(2) + (got.im as f64 - im * gain).powi(2);
        }
        let snr = 10.0 * (signal / error).log10();
        assert!(snr > 50.0, "only {snr:.1} dB");
    }

    #[test]
    fn matches_the_definition_at_any_level() {
        for peak in [300, 3_000, 32_767] {
            check(noise(peak as u32, peak), false);
            check(noise(peak as u32 + 1, peak), true);
        }
    }

    #[test]
    fn full_scale_tone_does_not_overflow() {
        check(Symbol([Sample::new(i16::MIN, i16::MIN); FFT_SIZE]), false);
        check(Symbol(core::array::from_fn(|n| root(37 * n as i32))), false);
    }
}
