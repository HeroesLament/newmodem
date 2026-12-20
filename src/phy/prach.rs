//! The first thing a phone sends: a long preamble of format 0, TS 38.211
//! sections 5.3.2 and 6.3.3.

use super::fft::synthesize_with as synthesize;
use super::fft::{self, root, Symbol};
use super::kernel::{self, Lanes, LANES};
use super::math::{clamp16, const_sin, rotate};
use super::prach_tables::ROOTS;
use super::{vectors_mut, Waveform, FFT_SIZE, MAX_FFT};

/// Subcarriers of the channel the preamble is placed in. For now the preamble
/// is made in the narrow waveform only.
const WIDTH: usize = Waveform::NARROW.width();
use crate::radio::Sample;

/// Subcarriers of the preamble, 1.25 kHz apart.
const LENGTH: usize = 839;
/// Preamble subcarriers in one of the data channel.
const FINER: usize = 12;
/// Samples of the preamble without its cyclic prefix.
const BODY: usize = FINER * FFT_SIZE;
const PREFIX: usize = 792;
/// Samples of the preamble.
pub const PREAMBLE: usize = PREFIX + BODY;

/// When and where a cell listens for preambles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Occasions {
    /// Every so many frames,
    period: u8,
    /// in the frame with this number among them,
    frame: u8,
    /// in this slot.
    pub slot: u8,
    /// First resource block.
    pub first_block: u16,
    /// Logical index of the first root sequence.
    pub root: u16,
    /// Cyclic shift between preambles, 0 for a root of its own for each.
    pub shift: u16,
}

impl Occasions {
    /// Reads the settings of the cell: rows of the tables of TS 38.211 for
    /// times (6.3.3.2-3) and for cyclic shifts (6.3.3.1-5). `None` for what
    /// version 1 does not know: more than one occasion in a frame, and short
    /// preambles.
    pub fn new(times: u8, first_block: u16, root: u16, shifts: u8) -> Option<Self> {
        let (period, frame, slot) = match times {
            0 => (16, 1, 9),
            1 => (8, 1, 9),
            2 => (4, 1, 9),
            3 => (2, 0, 9),
            4 => (2, 1, 9),
            5 => (2, 0, 4),
            6 => (2, 1, 4),
            n @ 7..=14 => (1, 0, 16 - n),
            _ => return None,
        };
        let shift = *SHIFTS.get(shifts as usize)?;
        (first_block as usize + 6 <= WIDTH / 12 && (root as usize) < ROOTS.len()).then_some(Self {
            period,
            frame,
            slot,
            first_block,
            root,
            shift,
        })
    }

    /// True if there is an occasion in slot `slot` of frame `frame`.
    pub fn at(&self, frame: u64, slot: usize) -> bool {
        slot == self.slot as usize && frame % self.period as u64 == self.frame as u64
    }

    /// Address of the answer to a preamble (TS 38.321, section 5.1.3).
    pub fn address(&self) -> u16 {
        1 + 14 * self.slot as u16
    }

    /// Writes preamble `number`, 0 to 63.
    ///
    /// # Panics
    /// If `out` is not [`PREAMBLE`] long or does not start on a multiple of 16
    /// bytes.
    pub fn write(&self, number: u8, out: &mut [Sample]) {
        assert!(out.len() == PREAMBLE);
        let per_root = if self.shift == 0 { 1 } else { LENGTH / self.shift as usize };
        let logical = self.root as usize + number as usize / per_root;
        let root_number = ROOTS[logical % ROOTS.len()] as usize;
        let shift = number as usize % per_root * self.shift as usize;
        let tones = Tones::new(root_number, shift);

        // Bin of the first subcarrier: those of the preamble sit in the middle
        // of their blocks.
        let first = FINER as i32 * (12 * self.first_block as i32 - WIDTH as i32 / 2) + 7;
        let body = &mut out[PREFIX..];
        let body = vectors_mut(body);
        body.fill(Lanes([0; LANES]));
        // The transform of twelve symbols in one is twelve of one symbol, each
        // over every twelfth bin, turned and added.
        let mut table = Symbol([Sample::new(1 << 14, 0); MAX_FFT]);
        let (mut x, mut y) = (Symbol::ZERO, Symbol::ZERO);
        for part in 0..FINER {
            if part > 0 {
                kernel::turn(&table, &SLOWEST, &Sample::new(1 << 14, 0), [14, 14], &mut x);
                kernel::copy(x.vectors(), table.vectors_mut());
            }
            x.vectors_mut().fill(Lanes([0; LANES]));
            let start = (part as i32 - first).rem_euclid(FINER as i32) as usize;
            for k in (start..LENGTH).step_by(FINER) {
                let bin = (first + k as i32).div_euclid(FINER as i32);
                let Sample { re, im } = tones.at(k);
                x.0[bin.rem_euclid(FFT_SIZE as i32) as usize] = Sample::new(im, re);
            }
            let done = fft::forward_with(&mut x, &mut y, FFT_SIZE) as i32;
            synthesize(&x, &table, 0, HALVINGS - done, &mut y);
            for (i, out) in body.chunks_exact_mut(FFT_SIZE / 4).enumerate() {
                let turn = ((part * i % FINER) as u64) << 32;
                kernel::add_turned(&y, &fine_root((turn / FINER as u64) as u32), out);
            }
        }
        out.copy_within(BODY.., 0);
    }
}

/// Halvings on the way to samples.
const HALVINGS: i32 = 6;

/// One turn, backwards, in the twelve symbols of a preamble: the first symbol.
/// 14 fraction bits.
static SLOWEST: Symbol = {
    let mut t = [Sample::ZERO; MAX_FFT];
    let mut n = 0;
    while n < FFT_SIZE {
        let turns = -(n as f64) / BODY as f64;
        t[n] = Sample::new(q14(const_sin(turns + 0.25)), q14(const_sin(turns)));
        n += 1;
    }
    Symbol(t)
};

/// Rounds to 14 fraction bits, in which 1 is exact.
const fn q14(x: f64) -> i16 {
    (x * 16_384.0 + if x < 0.0 { -0.5 } else { 0.5 }) as i16
}

/// `exp(j 2 pi turn / 2^32)`: the nearest root below in the table, and a
/// straight line from there.
fn fine_root(turn: u32) -> Sample {
    let r = root((turn >> 23) as i32);
    // 2 pi / 512 with 15 fraction bits is 402.
    let rest = (((turn >> 8 & 0x7fff) * 402) >> 15) as i32;
    let more = |a: i16, b: i32| clamp16(a as i32 + ((b * rest + (1 << 14)) >> 15));
    let Sample { re, im } = r;
    Sample::new(more(re, -(im as i32)).max(-i16::MAX), more(im, re as i32).max(-i16::MAX))
}

/// The preamble in frequency. Its root sequence is its own transform, but for
/// the order and the direction in which it turns.
struct Tones {
    root: usize,
    /// `root` times this is 1, modulo the length.
    inverse: usize,
    shift: usize,
}

impl Tones {
    const AMPLITUDE: i16 = 24_000;

    fn new(root: usize, shift: usize) -> Self {
        let inverse = (1..LENGTH).find(|i| i * root % LENGTH == 1).unwrap_or(1);
        Self { root, inverse, shift }
    }

    fn at(&self, k: usize) -> Sample {
        let s = self.inverse * k % LENGTH;
        let turns = (self.root * (s * (s + 1) / 2 % LENGTH) + k * self.shift) % LENGTH;
        let turn = ((turns as u64) << 32) / LENGTH as u64;
        rotate(Sample::new(Self::AMPLITUDE, 0), fine_root(turn as u32))
    }
}

/// TS 38.211, table 6.3.3.1-5, without restrictions.
const SHIFTS: [u16; 16] = [0, 13, 15, 18, 22, 26, 32, 38, 46, 59, 76, 93, 119, 167, 279, 419];

#[cfg(test)]
mod tests {
    use super::super::Aligned;
    use super::*;
    use std::f64::consts::{PI, TAU};

    /// Compares with the definition, in floating point.
    fn error_db(occasions: Occasions, number: u8) -> f64 {
        let mut out = Box::new(Aligned([Sample::ZERO; PREAMBLE]));
        occasions.write(number, &mut out.0);
        let out = &out.0;
        assert_eq!(out[..PREFIX], out[BODY..]);

        let per_root = if occasions.shift == 0 { 1 } else { LENGTH / occasions.shift as usize };
        let u = ROOTS[occasions.root as usize + number as usize / per_root] as u64;
        let shift = number as usize % per_root * occasions.shift as usize;
        let x: Vec<f64> = (0..LENGTH)
            .map(|n| ((n + shift) % LENGTH) as u64)
            .map(|i| -PI * (u * i * (i + 1) % 1678) as f64 / 839.0)
            .collect();
        let first = 12.0 * (12.0 * occasions.first_block as f64 - 150.0) + 7.0;
        let body = &out[PREFIX..];
        // Each subcarrier over its definition has to be the same number.
        let ratios: Vec<(f64, f64)> = (0..LENGTH)
            .map(|k| {
                let mut got = (0.0, 0.0);
                for (t, s) in body.iter().enumerate() {
                    let (sin, cos) = (-TAU * (first + k as f64) * t as f64 / BODY as f64).sin_cos();
                    got.0 += s.re as f64 * cos - s.im as f64 * sin;
                    got.1 += s.re as f64 * sin + s.im as f64 * cos;
                }
                let (mut re, mut im) = (0.0, 0.0);
                for (n, x) in x.iter().enumerate() {
                    let (sin, cos) = (x - TAU * ((n * k) % LENGTH) as f64 / LENGTH as f64).sin_cos();
                    re += cos;
                    im += sin;
                }
                let power = re * re + im * im;
                ((got.0 * re + got.1 * im) / power, (got.1 * re - got.0 * im) / power)
            })
            .collect();
        let n = LENGTH as f64;
        let mean = (ratios.iter().map(|r| r.0).sum::<f64>() / n, ratios.iter().map(|r| r.1).sum::<f64>() / n);
        let off: f64 = ratios.iter().map(|r| (r.0 - mean.0).powi(2) + (r.1 - mean.1).powi(2)).sum::<f64>() / n;
        10.0 * (off / (mean.0 * mean.0 + mean.1 * mean.1)).log10()
    }

    #[test]
    fn preambles_are_those_of_the_standard() {
        for (block, root, shifts, number) in [(8, 1, 0, 0), (8, 1, 0, 37), (0, 400, 0, 5), (19, 22, 5, 33)] {
            let e = error_db(Occasions::new(7, block, root, shifts).unwrap(), number);
            assert!(e < -45.0, "{e} dB at block {block}, root {root}, shifts {shifts}, number {number}");
        }
    }

    #[test]
    fn answers_to_slot_9_go_to_127() {
        let o = Occasions::new(7, 8, 1, 0).unwrap();
        assert_eq!((o.slot, o.address()), (9, 127));
    }
}
