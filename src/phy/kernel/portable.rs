use super::super::fft::{Order, Roots, Symbol, ROOT_BITS};
use super::super::resample::{Bias, Phase};
use super::super::upsample::{self, REACH};
use super::super::{parts, FFT_SIZE};
use super::{Bytes, Check, Lanes, Peak};
use crate::radio::Sample;

/// Largest part in `x`.
pub fn peak(x: &Symbol) -> Peak {
    Peak(x.0[..FFT_SIZE].iter().fold(0, |p, &s| larger(p, s)))
}

fn larger(p: u16, s: Sample) -> u16 {
    p.max(s.re.unsigned_abs()).max(s.im.unsigned_abs())
}

/// One stage of the transform, with the result halved `shift` times. Returns
/// its largest part.
pub(crate) fn stage(x: &Symbol, y: &mut Symbol, roots: &Roots, shift: u32) -> Peak {
    let shift = ROOT_BITS + shift;
    let mut peak = 0;
    let (sums, differences) = y.0[..FFT_SIZE].split_at_mut(FFT_SIZE / 2);
    for (((pair, w), sum), difference) in x.0[..FFT_SIZE].chunks_exact(2).zip(&roots.0).zip(sums).zip(differences) {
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

/// Polar decoding, first half: the weaker of `a` and `b`, with the product of
/// their signs.
pub fn weaker(a: &[Lanes], b: &[Lanes], out: &mut [Lanes]) {
    for ((out, a), b) in out.iter_mut().zip(a).zip(b) {
        for ((out, &a), &b) in out.0.iter_mut().zip(&a.0).zip(&b.0) {
            *out = a.min(b).max(0i16.saturating_sub(a.max(b)));
        }
    }
}

/// Polar decoding, second half: `b` plus `a` with the signs of `signs`, which
/// are +1 or -1.
pub fn combine(a: &[Lanes], b: &[Lanes], signs: &[Lanes], out: &mut [Lanes]) {
    for (((out, a), b), s) in out.iter_mut().zip(a).zip(b).zip(signs) {
        for (((out, &a), &b), &s) in out.0.iter_mut().zip(&a.0).zip(&b.0).zip(&s.0) {
            *out = b.saturating_add(a.wrapping_mul(s));
        }
    }
}

/// Multiplies the signs in `a` by those in `b`.
pub fn join(a: &mut [Lanes], b: &[Lanes]) {
    for (a, b) in a.iter_mut().zip(b) {
        for (a, &b) in a.0.iter_mut().zip(&b.0) {
            *a = a.wrapping_mul(b);
        }
    }
}

/// Sum of the products of `x` with `reference`, shifted right by `shift` and
/// cut off at 32 bits. `x` starts anywhere and has at least 8 values more than
/// `reference`, which the vector version may read. At most 256 vectors.
pub fn correlate(x: &[i16], reference: &[Lanes], shift: u32) -> i32 {
    assert!(x.len() >= (reference.len() + 1) * super::LANES);
    let values = reference.iter().flat_map(|l| &l.0);
    let sum = x.iter().zip(values).fold(0i64, |sum, (&x, &r)| sum + x as i64 * r as i64);
    (sum >> shift).clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

/// LDPC, first half: takes the last `message` of the check back out of
/// `soft`, puts the rest into `rest` and adds it to the check.
pub fn gather(soft: &[Bytes], message: &[Bytes], rest: &mut [Bytes], checks: &mut [Check]) {
    for (((soft, message), rest), check) in soft.iter().zip(message).zip(rest).zip(checks) {
        for i in 0..16 {
            let v = soft.0[i].saturating_sub(message.0[i]);
            let size = v.max(0i8.saturating_sub(v));
            rest.0[i] = v;
            check.second.0[i] = check.second.0[i].min(check.first.0[i].max(size));
            check.first.0[i] = check.first.0[i].min(size);
            check.sign.0[i] ^= v;
        }
    }
}

/// LDPC, second half: works out the check's new `message` to the same bits,
/// which is three quarters of the weakest other bit, and their new `soft`.
pub fn scatter(rest: &[Bytes], checks: &[Check], message: &mut [Bytes], soft: &mut [Bytes]) {
    for (((rest, check), message), soft) in rest.iter().zip(checks).zip(message).zip(soft) {
        for i in 0..16 {
            let v = rest.0[i];
            let size = v.max(0i8.saturating_sub(v));
            let weakest = if size == check.first.0[i] { check.second.0[i] } else { check.first.0[i] };
            let part = ((weakest as i16 * 3) >> 2) as i8;
            message.0[i] = if (check.sign.0[i] ^ v) < 0 { -part } else { part };
            soft.0[i] = v.saturating_add(message.0[i]);
        }
    }
}

/// Multiplies the samples from `x` by those of `table` and all by `turn`, and
/// halves them, so that nothing can overflow. `x` starts anywhere and has at
/// least 4 samples more than a symbol, which the vector version may read.
// On the ESP32-S3 the vector version takes its place.
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(dead_code))]
pub(crate) fn shift(x: &[Sample], table: &Symbol, turn: &Sample, out: &mut Symbol) {
    assert!(x.len() >= FFT_SIZE + 4);
    for ((out, &x), &w) in out.0[..FFT_SIZE].iter_mut().zip(x).zip(&table.0) {
        *out = mul(mul(x, w, ROOT_BITS + 1), *turn, ROOT_BITS);
    }
}

/// Multiplies the samples of `x` by those of `table`, shifts right by the first
/// of `bits`, multiplies all by `turn` and shifts by the second. What does not
/// fit is cut off at the top, so that the caller has to leave room.
pub fn turn(x: &Symbol, table: &Symbol, turn: &Sample, bits: [u32; 2], out: &mut Symbol) {
    for ((out, &x), &w) in out.0[..FFT_SIZE].iter_mut().zip(&x.0).zip(&table.0) {
        *out = mul(mul(x, w, bits[0]), *turn, bits[1]);
    }
}

/// Adds `x` times `turn`, which has 15 fraction bits, to `out`. As for
/// [`turn`](turn()), no product may be larger than a sample; sums may.
pub fn add_turned(x: &Symbol, turn: &Sample, out: &mut [Lanes]) {
    for (out, x) in out.iter_mut().zip(&x.vectors()[..FFT_SIZE / 4]) {
        for (out, x) in out.0.chunks_exact_mut(2).zip(x.0.chunks_exact(2)) {
            let v = mul(Sample::new(x[0], x[1]), *turn, 15);
            (out[0], out[1]) = (out[0].saturating_add(v.re), out[1].saturating_add(v.im));
        }
    }
}

/// Fills `out` with `size` where a bit of `signs` is 0 and with its negative
/// where it is 1, the lowest bit first.
pub fn signed(signs: &[u8], size: i16, out: &mut [Lanes]) {
    for (out, signs) in out.iter_mut().zip(signs) {
        out.0 = core::array::from_fn(|i| if signs >> i & 1 == 1 { -size } else { size });
    }
}

/// Adds to `sum` the bits of `ring` from bit `bits`, below 32, on. `ring` has
/// one word more than `sum`.
pub fn add_shifted(sum: &mut [u32], ring: &[u32], bits: u32) {
    assert!(ring.len() > sum.len());
    for (sum, w) in sum.iter_mut().zip(ring.windows(2)) {
        *sum ^= w[0] >> bits | w[1] << 1 << (31 - bits);
    }
}

/// Swaps the two parts of every sample.
pub fn swap(x: &mut Symbol) {
    x.0[..FFT_SIZE].iter_mut().for_each(|s| *s = Sample::new(s.im, s.re));
}

fn mul(a: Sample, b: Sample, bits: u32) -> Sample {
    let (ar, ai, br, bi) = (a.re as i32, a.im as i32, b.re as i32, b.im as i32);
    Sample::new(((ar * br - ai * bi) >> bits) as i16, ((ar * bi + ai * br) >> bits) as i16)
}

/// Puts every sample of `x` at its place with the bits in reverse.
pub(crate) fn reorder(x: &Symbol, _: &Order, out: &mut Symbol) {
    for (i, &x) in x.0[..FFT_SIZE].iter().enumerate() {
        out.0[i.reverse_bits() >> (usize::BITS - FFT_SIZE.trailing_zeros())] = x;
    }
}

/// Copies vectors.
pub fn copy(from: &[Lanes], to: &mut [Lanes]) {
    to.iter_mut().zip(from).for_each(|(to, from)| *to = *from);
}

/// Takes out of the reference subcarriers `y` the signs that were sent on
/// them, two bits each: multiplies by the conjugate of `(1 - 2a) + j (1 - 2b)`
/// and halves.
pub fn unsign(y: &mut [Lanes], signs: &[u8]) {
    for (y, signs) in y.iter_mut().zip(signs) {
        for (i, y) in y.0.chunks_exact_mut(2).enumerate() {
            let sign = |bit: usize| 1 - 2 * (signs >> bit & 1) as i32;
            let (re, im, a, b) = (y[0] as i32, y[1] as i32, sign(2 * i), sign(2 * i + 1));
            y[0] = ((re * a + im * b) >> 1) as i16;
            y[1] = ((im * a - re * b) >> 1) as i16;
        }
    }
}

/// Removes the channel `h` from the samples `y` and leaves soft bits, eight
/// samples to a vector: products shifted right by `shift`, cut off at 127.
pub fn demap(y: &[Lanes], h: &[Lanes], shift: u32, out: &mut [Bytes]) {
    for ((out, y), h) in out.iter_mut().zip(y.chunks_exact(2)).zip(h.chunks_exact(2)) {
        for i in 0..8 {
            let part = |v: &[Lanes], j: usize| v[(2 * i + j) / 8].0[(2 * i + j) % 8] as i32;
            let (yr, yi, hr, hi) = (part(y, 0), part(y, 1), part(h, 0), part(h, 1));
            let re = ((yr * hr + yi * hi) >> shift) as i16;
            let im = ((yi * hr - yr * hi) >> shift) as i16;
            out.0[2 * i] = re.clamp(-127, 127) as i8;
            out.0[2 * i + 1] = im.clamp(-127, 127) as i8;
        }
    }
}

/// Sum of the squares of all values.
pub fn power(x: &[Bytes]) -> u32 {
    x.iter().flat_map(|v| v.0).map(|v| (v as i32 * v as i32) as u32).sum()
}

/// Multiplies all values by `weight`, from 0 to 64, in 64ths.
pub fn weigh(x: &mut [Bytes], weight: i8) {
    x.iter_mut().flat_map(|v| &mut v.0).for_each(|v| *v = ((*v as i16 * weight as i16) >> 6) as i8);
}

/// Changes the sign of each value whose bit in `signs` is 1, the lowest bit
/// first.
pub fn flip(x: &mut [Bytes], signs: &[[u8; 2]]) {
    for (x, signs) in x.iter_mut().zip(signs) {
        for (i, v) in x.0.iter_mut().enumerate() {
            *v = if signs[i / 8] >> (i % 8) & 1 == 1 { 0i8.saturating_sub(*v) } else { *v };
        }
    }
}

/// Deals the values of `x` out to `first` and `second` in turn. `x` holds an
/// even number of vectors.
pub fn split(x: &[Bytes], first: &mut [Bytes], second: &mut [Bytes]) {
    for ((x, first), second) in x.chunks_exact(2).zip(first).zip(second) {
        for i in 0..16 {
            first.0[i] = x[2 * i / 16].0[2 * i % 16];
            second.0[i] = x[(2 * i + 1) / 16].0[(2 * i + 1) % 16];
        }
    }
}

/// Reads `from`, a ring of `z` values, from place `shift` on into whole
/// vectors of `to`. The ring is followed by a copy of its first 16 values and
/// 16 more of any kind. `z` is at least 16.
pub fn rotate(from: &[Bytes], z: usize, shift: usize, to: &mut [Bytes]) {
    assert!(z >= 16 && shift < z && 16 * from.len() >= z + 32 && 16 * to.len() < z + 16);
    let from = super::flat(from);
    let mut at = shift;
    for to in to {
        to.0.copy_from_slice(&from[at..at + 16]);
        at += 16;
        if at >= z {
            at -= z;
        }
    }
}

/// Makes 12 samples out of every 25. Output `n` is the sum of the 8 from
/// `input[n * 25 / 12]` on, times the taps of phase `n % 12`, and of `bias`,
/// over 32,768. For [`resample`](mod@crate::phy::resample).
pub fn resample(input: &[Sample], out: &mut [Sample], phases: &[Phase; 12], bias: &Bias) {
    for (n, out) in out.iter_mut().enumerate() {
        let from = n * 25 / 12;
        let x = parts(&input[from..from + 8]);
        let part = |i: usize| {
            let taps = phases[n % 12][i].iter().flat_map(|t| t.0);
            let sum: i64 = x.iter().zip(taps).map(|(&x, t)| x as i64 * t as i64).sum();
            ((sum + bias.0[i]) >> 15).clamp(i16::MIN as i64, i16::MAX as i64) as i16
        };
        *out = Sample::new(part(0), part(1));
    }
}

/// Sets everything to zero.
pub fn zero(x: &mut [Lanes]) {
    x.fill(Lanes([0; 8]));
}

/// Largest size of a value.
pub fn loudest(x: &[Lanes]) -> u16 {
    x.iter().flat_map(|l| l.0).fold(0, |peak, v| peak.max(v.unsigned_abs().min(i16::MAX as u16)))
}

/// Multiplies by `gain` over 1,024. The results have to fit.
pub fn amplify(x: &mut [Lanes], gain: i16) {
    x.iter_mut().flat_map(|l| &mut l.0).for_each(|v| *v = ((*v as i32 * gain as i32) >> 10) as i16);
}

/// Brings values down to 8 bits: times `scale` over 32,768, and no further
/// from zero than `limit`, which is at most 127. They end up in the first half of the memory of `x`, in
/// the same order, which has to be a whole number of pairs of vectors. For a
/// processor that puts the low byte first.
pub fn narrow(x: &mut [Lanes], scale: i16, limit: i16) {
    assert!(x.len() % 2 == 0 && (0..128).contains(&limit));
    let small = |v: i16| ((v as i32 * scale as i32) >> 15).clamp(-limit as i32, limit as i32) as u8 as u16;
    for p in 0..x.len() / 2 {
        let (a, b) = (x[2 * p].0, x[2 * p + 1].0);
        x[p].0 = core::array::from_fn(|l| {
            let two = if l < 4 { [a[2 * l], a[2 * l + 1]] } else { [b[2 * l - 8], b[2 * l - 7]] };
            (small(two[0]) | small(two[1]) << 8) as i16
        });
    }
}

/// Undoes [`narrow`], but for the scale: bytes in the second half of the
/// memory of `x` become values 256 times as large, which fill it.
pub fn widen(x: &mut [Lanes]) {
    assert!(x.len() % 2 == 0);
    let half = x.len() / 2;
    for v in 0..x.len() {
        let from = x[half + v / 2].0;
        x[v].0 = core::array::from_fn(|l| {
            let two = from[4 * (v % 2) + l / 2].to_le_bytes();
            (two[l % 2] as i8 as i16) << 8
        });
    }
}

/// Makes a group of 4 words for each phase: the sums of 7 samples of `input`
/// times the taps, over 16,384, as a pair of 16 bits shifted right by 6. For
/// [`fill`](crate::phy::upsample::fill).
pub fn upsample(input: &[Sample], phases: &[upsample::Phase], out: &mut [[u32; 4]]) {
    assert!(phases.len() == out.len());
    let mut from = 0;
    for (phase, out) in phases.iter().zip(out) {
        for (lane, word) in out.iter_mut().enumerate() {
            let mut sums = [0i64; 2];
            for (x, taps) in input[from..from + REACH].iter().zip(&phase.taps) {
                sums[0] += x.re as i64 * taps.0[2 * lane] as i64;
                sums[1] += x.im as i64 * taps.0[2 * lane + 1] as i64;
            }
            let [re, im] = sums.map(|s| (s >> 14).clamp(i16::MIN as i64, i16::MAX as i64) as i32);
            *word = ((im << 16 | re & 0xffff) >> 6) as u32;
        }
        from = (from as i32 + REACH as i32 - 1 + phase.step[0] / 4) as usize;
    }
}

/// Takes the two lowest groups of 10 bits out of each word and puts them at the
/// top of 16, in the same order.
pub fn unpack(words: &[[u32; 4]], out: &mut [Lanes]) {
    assert!(words.len() == out.len());
    for (four, out) in words.iter().zip(out) {
        for (w, two) in four.iter().zip(out.0.chunks_exact_mut(2)) {
            two.copy_from_slice(&[(w << 6) as i16, (w >> 10 << 6) as i16]);
        }
    }
}
