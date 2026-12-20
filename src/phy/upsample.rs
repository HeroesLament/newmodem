//! Brings bursts to the rate at which the ESP32-S3 can play them, 40 MHz, as
//! the words its converters take.

use super::kernel::{self, Lanes};
use crate::radio::Sample;

/// Samples a second that come out.
pub const OUTPUT_HZ: u32 = 40_000_000;

/// 40 is 125/24 of 7.68.
const UP: usize = 125;
const DOWN: usize = 24;
const _: () = assert!(super::SAMPLE_RATE_HZ as usize / DOWN * UP == OUTPUT_HZ as usize);
/// Input samples that each output sample is made of.
const TAPS: usize = 6;
/// The same for four output samples in a row, which are made together.
pub const REACH: usize = TAPS + 1;
/// Samples before the first one that are needed, which is the first in what
/// [`fill`] is given.
pub const BEFORE: usize = TAPS / 2 - 1;
/// Output samples in a group.
pub const GROUP: usize = 4;

/// First half of a low pass that is the same both ways, 125 steps to an input
/// sample, as 1/16,384. With the least square error: one up to 2.25 MHz, where
/// a 5 MHz channel ends, and zero around every multiple of 7.68 MHz, where
/// copies of it are. Within 1.3 % of the one, and 48 dB below for the other.
#[rustfmt::skip]
const HALF: [i16; UP * TAPS / 2] = [
    23, 35, 47, 60, 72, 84, 96, 108, 121, 133, 145, 157, 168, 180, 192,
    204, 215, 227, 238, 249, 260, 271, 282, 293, 303, 314, 324, 334, 344, 353,
    363, 372, 381, 390, 399, 407, 416, 424, 432, 439, 446, 454, 460, 467, 473,
    479, 485, 491, 496, 501, 505, 510, 514, 518, 521, 524, 527, 530, 532, 534,
    535, 536, 537, 538, 538, 538, 538, 537, 536, 534, 532, 530, 528, 525, 522,
    518, 514, 510, 505, 500, 495, 489, 483, 477, 470, 463, 456, 448, 440, 431,
    422, 413, 404, 394, 384, 373, 362, 351, 340, 328, 316, 303, 291, 278, 264,
    251, 237, 222, 208, 193, 178, 163, 147, 131, 115, 99, 82, 66, 49, 31,
    14, -4, -22, -40, -58, -106, -151, -196, -241, -287, -332, -378, -423, -469, -514,
    -559, -605, -650, -695, -740, -785, -830, -874, -918, -962, -1006, -1049, -1092, -1135, -1177,
    -1219, -1260, -1301, -1342, -1382, -1421, -1460, -1498, -1536, -1573, -1610, -1645, -1680, -1715, -1748,
    -1781, -1813, -1844, -1875, -1904, -1933, -1960, -1987, -2013, -2037, -2061, -2084, -2106, -2126, -2146,
    -2164, -2182, -2198, -2213, -2227, -2239, -2250, -2261, -2269, -2277, -2283, -2288, -2292, -2294, -2295,
    -2294, -2292, -2289, -2284, -2278, -2270, -2261, -2250, -2238, -2224, -2209, -2192, -2174, -2154, -2132,
    -2109, -2084, -2058, -2030, -2000, -1969, -1936, -1901, -1865, -1827, -1787, -1746, -1703, -1658, -1612,
    -1564, -1514, -1462, -1409, -1354, -1298, -1239, -1179, -1117, -1054, -988, -921, -853, -782, -710,
    -636, -561, -483, -404, -324, -241, -157, -72, 15, 104, 226, 358, 492, 627, 764,
    902, 1042, 1183, 1326, 1469, 1615, 1761, 1909, 2058, 2208, 2359, 2511, 2664, 2819, 2974,
    3130, 3288, 3446, 3604, 3764, 3924, 4085, 4247, 4409, 4572, 4735, 4899, 5063, 5228, 5393,
    5558, 5723, 5889, 6055, 6221, 6387, 6553, 6719, 6885, 7051, 7216, 7382, 7547, 7712, 7877,
    8041, 8205, 8368, 8531, 8693, 8855, 9016, 9176, 9335, 9494, 9652, 9809, 9965, 10120, 10274,
    10427, 10579, 10730, 10880, 11028, 11175, 11321, 11465, 11608, 11750, 11890, 12028, 12165, 12301, 12434,
    12566, 12697, 12825, 12952, 13077, 13200, 13321, 13440, 13557, 13672, 13785, 13896, 14005, 14111, 14216,
    14318, 14418, 14515, 14611, 14703, 14794, 14882, 14968, 15051, 15131, 15209, 15285, 15358, 15428, 15496,
    15561, 15623, 15683, 15740, 15794, 15845, 15894, 15940, 15982, 16023, 16060, 16094, 16125, 16154, 16180,
];

const fn tap(i: isize) -> i16 {
    let all = 2 * HALF.len() as isize;
    if i < 0 || i >= all {
        0
    } else if i < all / 2 {
        HALF[i as usize]
    } else {
        HALF[(all - 1 - i) as usize]
    }
}

/// How one group is made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Phase {
    /// What the kernel multiplies each input sample with. The imaginary parts
    /// get 1/64 of the real ones, so that the two end up next to each other in
    /// a word of which the 6 lowest bits are dropped.
    pub taps: [Lanes; REACH],
    /// Bytes from the last input sample of this group to the first of the next
    /// one, and the number of the first one of this group. Then nothing.
    pub step: [i32; 4],
}

/// Groups until everything starts again.
const GROUPS: usize = UP;
/// Input samples that this takes.
#[cfg(test)]
const TAKEN: usize = GROUPS * GROUP * DOWN / UP;

// Where constants are is too slow on the chip.
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), unsafe(link_section = ".data.nrwave"))]
#[allow(unsafe_code)]
static PHASES: [Phase; GROUPS] = {
    let mut phases = [Phase { taps: [Lanes([0; 8]); REACH], step: [0; 4] }; GROUPS];
    let mut g = 0;
    while g < GROUPS {
        let base = g * GROUP * DOWN / UP;
        let mut i = 0;
        while i < REACH * GROUP {
            let (j, lane) = (i / GROUP, i % GROUP);
            let at = (g * GROUP + lane) * DOWN;
            let (whole, part) = (at / UP - base, at % UP);
            let value = tap(part as isize + UP as isize * (whole + BEFORE + TAPS / 2) as isize - (UP * j) as isize);
            phases[g].taps[j].0[2 * lane] = value;
            phases[g].taps[j].0[2 * lane + 1] = (value + 32) >> 6;
            i += 1;
        }
        let next = (g + 1) * GROUP * DOWN / UP;
        phases[g].step[0] = 4 * ((next - base) as i32 - (REACH as i32 - 1));
        g += 1;
    }
    phases
};

/// Input samples that are used up once `groups` have been made.
pub const fn used(groups: usize) -> usize {
    groups * GROUP * DOWN / UP
}

/// Input samples needed for `groups`, with those before the first one.
pub const fn needed(groups: usize) -> usize {
    if groups == 0 {
        0
    } else {
        used(groups - 1) + REACH
    }
}

/// Makes groups number `first` and on. `input` starts [`BEFORE`] samples before
/// sample [`used`]`(first)`. The real part goes to the 10 lowest bits of each
/// word, the imaginary one to the next 10, and what is above has no meaning.
///
/// The filter can add a quarter to the largest part there is; more than
/// [`LOUDEST`] may go over the edge.
///
/// # Panics
/// If `input` is shorter than it has to be for `out`.
#[inline(always)]
pub fn fill(input: &[Sample], first: usize, out: &mut [[u32; GROUP]]) {
    let mut done = 0;
    while done < out.len() {
        let phase = (first + done) % GROUPS;
        let count = (GROUPS - phase).min(out.len() - done);
        let from = used(first + done) - used(first);
        let input = &input[from..from + used(phase + count - 1) - used(phase) + REACH];
        kernel::upsample(input, &PHASES[phase..phase + count], &mut out[done..done + count]);
        done += count;
    }
}

/// Largest real or imaginary part that [`fill`] may be given.
pub const LOUDEST: i16 = 26_000;

/// The gain for [`amplify`] that makes a burst as loud as [`fill`] takes it.
#[inline(always)]
pub fn gain(burst: &[Sample]) -> i16 {
    // Only whole vectors can be done at once.
    let (whole, rest) =
        if burst.as_ptr().addr() % 16 == 0 { burst.split_at(burst.len() / 4 * 4) } else { (&[][..], burst) };
    let rest = rest.iter().map(|s| s.re.unsigned_abs().max(s.im.unsigned_abs())).max().unwrap_or(0);
    let peak = if whole.is_empty() { rest } else { rest.max(kernel::loudest(super::vectors(whole))) }.max(1);
    (((LOUDEST as i32) << 10) / peak as i32).min(i16::MAX as i32) as i16
}

/// Multiplies by a [`gain`].
///
/// # Panics
/// If `x` does not fill vectors or does not start on a multiple of 16 bytes.
#[inline(always)]
pub fn amplify(x: &mut [Sample], gain: i16) {
    kernel::amplify(super::vectors_mut(x), gain);
}

/// The largest that [`narrow`] leaves, which [`widen`] makes [`LOUDEST`].
const NARROW: i16 = LOUDEST >> 8;

/// The scale for [`narrow`] of samples whose parts have this mean size: four
/// times as much just fits, which hardly any is.
pub fn narrowing(mean: u32) -> i16 {
    (((NARROW as u32) << 15) / (4 * mean.max(1))).min(i16::MAX as u32) as i16
}

/// Brings samples down to two bytes each, in the first half of their memory,
/// for where moving them is what takes the time. The quietest bursts lose the
/// most, and still keep 30 dB.
///
/// # Panics
/// If `x` is not a multiple of 8 samples or does not start on a multiple of 16
/// bytes.
#[inline(always)]
pub fn narrow(x: &mut [Sample], scale: i16) {
    kernel::narrow(super::vectors_mut(x), scale, NARROW);
}

/// Makes samples again of bytes in the second half of the memory of `x`, about
/// as loud as [`fill`] takes them at most where [`narrow`] cut them off.
///
/// # Panics
/// As [`narrow`].
#[inline(always)]
pub fn widen(x: &mut [Sample]) {
    kernel::widen(super::vectors_mut(x));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn narrow_samples_come_back_scaled() {
        #[repr(align(16))]
        struct Aligned([Sample; 24]);
        let mut x = Aligned(core::array::from_fn(|i| Sample::new(900 * i as i16 - 9_000, 7_000 - 613 * i as i16)));
        let before = x.0;
        let scale = narrowing(2_000);
        narrow(&mut x.0, scale);
        // What is read back is in the second half of where it is put.
        x.0.copy_within(..12, 4);
        let (back, _) = x.0.split_at_mut(16);
        back.copy_within(4..12, 8);
        widen(back);
        for (b, a) in back.iter().zip(&before[..16]) {
            for (b, a) in [(b.re, a.re), (b.im, a.im)] {
                let small = ((a as i32 * scale as i32) >> 15).clamp(-101, 101);
                assert_eq!(b as i32, small << 8);
                assert!((small * 8_000 / 101 - a as i32).abs() < 100 || small.abs() == 101);
            }
        }
    }

    fn part(word: u32) -> i32 {
        ((word << 22) as i32) >> 22
    }

    #[test]
    fn keeps_the_signal_and_drops_its_copies() {
        for hz in [0.0, 0.4e6, -1.5e6, 2.25e6] {
            let tone = |t: f64| {
                let a = core::f64::consts::TAU * hz * t;
                (24_000.0 * a.cos(), 24_000.0 * a.sin())
            };
            let input: Vec<Sample> = (0..2_000)
                .map(|n| tone((n as f64 - BEFORE as f64) / 7.68e6))
                .map(|(re, im)| Sample::new(re.round() as i16, im.round() as i16))
                .collect();
            // In pieces of odd sizes.
            let mut out = vec![[0; GROUP]; 2_400];
            let mut first = 0;
            for piece in out.chunks_mut(331) {
                fill(&input[used(first)..], first, piece);
                first += piece.len();
            }
            let (mut off, mut worst) = (0.0f64, 0.0f64);
            for (n, &word) in out.iter().flatten().enumerate() {
                let (re, im) = tone(n as f64 / 40e6);
                let error = (part(word) as f64 + 0.5 - re / 64.0).hypot(part(word >> 10) as f64 + 0.5 - im / 64.0);
                off += error * error;
                worst = worst.max(error);
            }
            let off = (off / (4 * out.len()) as f64).sqrt() / 375.0;
            assert!(off < 0.015 && worst < 375.0 * 0.025, "{hz}: {off} {worst}");
        }
    }

    #[test]
    fn makes_bursts_loud() {
        #[repr(align(16))]
        struct Burst([Sample; 12]);
        let mut burst = Burst([Sample::new(70, -900); 12]);
        burst.0[10].im = 1_300;
        for from in 0..3 {
            assert_eq!(gain(&burst.0[from..]), 20_480);
        }
        amplify(&mut burst.0, 20_480);
        assert_eq!((burst.0[0], burst.0[10].im), (Sample::new(1_400, -18_000), LOUDEST));
    }

    #[test]
    fn starts_again_after_whole_samples() {
        assert_eq!(used(GROUPS), TAKEN);
        assert_eq!(needed(1), REACH);
        assert!(PHASES.iter().map(|p| p.step[0] / 4 + REACH as i32 - 1).sum::<i32>() == TAKEN as i32);
    }
}
