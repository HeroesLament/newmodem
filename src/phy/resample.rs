//! Brings recordings of a radio that samples at 16 MHz, like that of the
//! ESP32-S3, to the rate of the library.

use super::kernel::{self, Lanes};
use super::samples;
use super::SAMPLE_RATE_HZ;
use crate::radio::Sample;

/// Samples a second that go in.
pub const INPUT_HZ: u32 = 16_000_000;

/// 7.68 is 12/25 of 16.
const UP: usize = 12;
const DOWN: usize = 25;
const _: () = assert!(INPUT_HZ as usize / DOWN * UP == SAMPLE_RATE_HZ as usize);
/// Input samples that each output sample is made of.
pub const TAPS: usize = 8;

/// A low pass for each of the positions that an output sample can have between
/// two input samples, with the least square error: one up to 2.25 MHz, where a
/// 5 MHz channel ends, and zero from 5.43 MHz on, which would fold onto it. This
/// is short, as the chip has to keep up. QPSK does not mind what it misses.
#[rustfmt::skip]
const FILTER: [[i16; TAPS]; UP] = [
    [-789, 1089, 8516, 14699, 11002, 1863, -2401, -1211],
    [-909, 639, 7970, 14671, 11559, 2378, -2284, -1256],
    [-1014, 215, 7414, 14587, 12079, 2908, -2134, -1287],
    [-1102, -183, 6849, 14451, 12558, 3452, -1951, -1306],
    [-1175, -554, 6280, 14262, 12994, 4006, -1735, -1310],
    [-1232, -895, 5709, 14019, 13384, 4569, -1487, -1299],
    [-1273, -1207, 5137, 13727, 13727, 5137, -1207, -1273],
    [-1299, -1487, 4569, 13384, 14019, 5709, -895, -1232],
    [-1310, -1735, 4006, 12994, 14262, 6280, -554, -1175],
    [-1306, -1951, 3452, 12558, 14451, 6849, -183, -1102],
    [-1287, -2134, 2908, 12079, 14587, 7414, 215, -1014],
    [-1256, -2284, 2378, 11559, 14671, 7970, 639, -909],
];

/// What the kernel multiplies with: the taps for the real parts of samples, with
/// zeros for the others, and then the same for the imaginary parts.
pub type Phase = [[Lanes; TAPS / 4]; 2];

static PHASES: [Phase; UP] = PHASES_VALUE;
const PHASES_VALUE: [Phase; UP] = {
    let mut phases = [[[Lanes([0; 8]); TAPS / 4]; 2]; UP];
    let mut i = 0;
    while i < UP * TAPS {
        let (phase, tap) = (i / TAPS, i % TAPS);
        let value = FILTER[phase][tap];
        phases[phase][0][tap / 4].0[tap % 4 * 2] = value;
        phases[phase][1][tap / 4].0[tap % 4 * 2 + 1] = value;
        i += 1;
    }
    phases
};

/// The same for samples whose parts have changed places.
static SWAPPED: [Phase; UP] = {
    let mut phases = PHASES_VALUE;
    let mut i = 0;
    while i < UP {
        phases[i] = [PHASES_VALUE[i][1], PHASES_VALUE[i][0]];
        i += 1;
    }
    phases
};

/// Most output samples that `input` samples are enough for.
pub const fn output_len(input: usize) -> usize {
    if input < TAPS {
        0
    } else {
        ((input - TAPS) * UP + UP - 1) / DOWN + 1
    }
}

/// Converts `input` and fills `out`. Sample `n` of it lies 3 + 25/12 `n`
/// samples into the input.
///
/// # Panics
/// If `out` is longer than [`output_len`].
pub fn resample(input: &[Sample], out: &mut [Sample]) {
    assert!(out.len() <= output_len(input.len()));
    kernel::resample(input, out, &PHASES, &HALF);
}

/// For rounding.
const HALF: Bias = Bias([1 << 14; 2]);

/// What the sums of the kernel start with, for both parts.
#[derive(Clone, Copy, Debug)]
#[repr(C, align(16))]
pub struct Bias(pub [i64; 2]);

/// The converter's output of an ESP32-S3: 10 bits for the imaginary part, and
/// above them 10 bits for the real one. Keeps track of how far their mean is
/// from zero, and takes it out.
#[derive(Clone, Copy, Debug)]
pub struct Raw {
    /// Mean of both parts, in 16ths.
    mean: [i32; 2],
    /// The filter, kept here so that it is in memory that is as fast as that of
    /// the caller.
    phases: [Phase; UP],
}

impl Default for Raw {
    fn default() -> Self {
        Self { mean: [0; 2], phases: SWAPPED }
    }
}

impl Raw {
    /// Samples looked at for the mean: one in so many, which is no frequency
    /// that is likely to be there.
    const STEP: usize = 29;

    /// Unpacks `words` to where [`convert`](Self::convert) takes them from.
    ///
    /// # Panics
    /// If they do not fill vectors, or `out` is not as long.
    #[inline(always)]
    pub fn unpack(words: &[[u32; 4]], out: &mut [Lanes]) {
        kernel::unpack(words, out);
    }

    /// Like [`resample`], for what was unpacked.
    ///
    /// # Panics
    /// If `out` is longer than [`output_len`].
    #[inline(always)]
    pub fn convert(&mut self, input: &[Lanes], out: &mut [Sample]) {
        let input = samples(input);
        assert!(out.len() <= output_len(input.len()));
        let (mut sums, mut count) = ([0, 0], 0);
        for s in input.iter().step_by(Self::STEP) {
            // The parts have changed places.
            sums = [sums[0] + s.im as i32, sums[1] + s.re as i32];
            count += 1;
        }
        for (mean, sum) in self.mean.iter_mut().zip(sums) {
            *mean += (sum * 16 / count - *mean) / 8;
        }
        let bias = Bias(self.mean.map(|m| (1 << 14) - ((m as i64) << 11)));
        kernel::resample(input, out, &self.phases, &bias);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(hz: f64, rate: f64, at: f64) -> (f64, f64) {
        let a = (at / rate * hz * core::f64::consts::TAU).sin_cos();
        (10_000.0 * a.1, 10_000.0 * a.0)
    }

    #[test]
    fn keeps_the_channel_and_drops_the_rest() {
        for (hz, kept) in [(0.0, true), (1e6, true), (-2.25e6, true), (5.5e6, false), (-7e6, false)] {
            let input: Vec<Sample> = (0..2_000)
                .map(|n| tone(hz, 16e6, n as f64))
                .map(|(re, im)| Sample::new(re.round() as i16, im.round() as i16))
                .collect();
            let mut out = vec![Sample::ZERO; output_len(input.len())];
            resample(&input, &mut out);
            let mut worst = 0.0f64;
            for (n, s) in out.iter().enumerate() {
                let (re, im) = if kept { tone(hz, 16e6, 3.0 + n as f64 * 25.0 / 12.0) } else { (0.0, 0.0) };
                worst = worst.max((s.re as f64 - re).hypot(s.im as f64 - im));
            }
            assert!(worst < 1_100.0, "{hz}: {worst}");
        }
    }

    #[test]
    fn unpacks_and_centres() {
        // A tone and an offset, in 10 bits.
        let words: Vec<[u32; 4]> = (0..4_000)
            .map(|n| tone(1e6, 16e6, n as f64))
            .map(|(re, im)| {
                ((re / 64.0 + 30.0).round() as i32 as u32 & 0x3ff) << 10
                    | (im / 64.0 - 50.0).round() as i32 as u32 & 0x3ff
            })
            // Whatever is above does not count.
            .map(|w| w | 0xabc0_0000)
            .collect::<Vec<u32>>()
            .chunks_exact(4)
            .map(|c| c.try_into().unwrap())
            .collect();
        let mut lanes = vec![Lanes([0; 8]); words.len()];
        Raw::unpack(&words, &mut lanes);
        let mut out = vec![Sample::ZERO; output_len(4 * lanes.len())];
        let mut raw = Raw::default();
        (0..60).for_each(|_| raw.convert(&lanes, &mut out));
        let mut worst = 0.0f64;
        for (n, s) in out.iter().enumerate() {
            let (re, im) = tone(1e6, 16e6, 3.0 + n as f64 * 25.0 / 12.0);
            worst = worst.max((s.re as f64 - re).hypot(s.im as f64 - im));
        }
        assert!(worst < 700.0, "{worst}");
    }
}
