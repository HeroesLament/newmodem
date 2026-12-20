//! Polar code of the downlink broadcast and control channels, TS 38.212
//! sections 5.3.1 and 5.4.1.

mod tables {
    include!("polar_tables.rs");
}
use super::kernel::{self, Lanes, LANES};
use tables::{INTERLEAVER, RELIABILITY, SUB_BLOCKS};

/// Longest code word the downlink uses, before rate matching.
pub const N_MAX: usize = 512;
/// Most bits in one block, checksum included.
pub const K_MAX: usize = 164;
/// Fewest bits in one block, checksum included.
pub const K_MIN: usize = 36;

/// How one block of `k` bits maps onto `e` transmitted bits.
#[derive(Clone, Debug)]
pub struct Code {
    k: usize,
    e: usize,
    log2_n: u32,
    /// Eight places of the code to a byte, the first one lowest: 1 where it
    /// carries an information bit.
    info: [u8; N_MAX / LANES],
    /// Information bits before each byte of `info`.
    before: [u8; N_MAX / LANES + 1],
}

/// What rate matching did to fit the code word into the transmitted bits.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Matching {
    Repeat,
    Puncture,
    Shorten,
}

impl Code {
    /// Works out the code for `k` bits, checksum included, sent as `e` bits.
    ///
    /// Returns `None` where the standard defines no downlink code.
    pub fn new(k: usize, e: usize) -> Option<Self> {
        if !(K_MIN..=K_MAX).contains(&k) || e <= k || e > 8192 {
            return None;
        }
        let log2_e = e.next_power_of_two().trailing_zeros();
        let n1 = if 8 * e <= 9 << (log2_e - 1) && 16 * k < 9 * e { log2_e - 1 } else { log2_e };
        let n2 = k.next_power_of_two().trailing_zeros() + 3;
        let log2_n = n1.min(n2).clamp(5, 9);
        let mut code = Self { k, e, log2_n, info: [0; N_MAX / LANES], before: [0; N_MAX / LANES + 1] };

        let n = code.n();
        // Bits that are not sent must not carry information.
        let mut usable = [true; N_MAX];
        match code.matching() {
            Matching::Repeat => {}
            Matching::Puncture => {
                for i in 0..n - e {
                    usable[code.interleaved(i)] = false;
                }
                let also = if 4 * e >= 3 * n { (3 * n).div_ceil(4) - e / 2 } else { (9 * n).div_ceil(16) - e / 4 };
                usable[..also].fill(false);
            }
            Matching::Shorten => {
                for i in e..n {
                    usable[code.interleaved(i)] = false;
                }
            }
        }
        let best = RELIABILITY.iter().rev().map(|&i| i as usize).filter(|&i| i < n && usable[i]);
        let mut placed = 0;
        for i in best.take(k) {
            code.info[i / LANES] |= 1 << (i % LANES);
            placed += 1;
        }
        for i in 0..code.info.len() {
            code.before[i + 1] = code.before[i] + code.info[i].count_ones() as u8;
        }
        (placed == k).then_some(code)
    }

    fn n(&self) -> usize {
        1 << self.log2_n
    }

    fn matching(&self) -> Matching {
        if self.e >= self.n() {
            Matching::Repeat
        } else if 16 * self.k <= 7 * self.e {
            Matching::Puncture
        } else {
            Matching::Shorten
        }
    }

    /// Places of the information bits in the code, in order.
    fn places(&self) -> impl Iterator<Item = usize> + '_ {
        let bytes = self.info[..self.n() / LANES].iter().enumerate().filter(|(_, &info)| info != 0);
        bytes.flat_map(|(i, &info)| {
            let mut left = info;
            core::iter::from_fn(move || {
                let next = (left != 0).then(|| LANES * i + left.trailing_zeros() as usize);
                left &= left.wrapping_sub(1);
                next
            })
        })
    }

    /// Position in the code word of bit `i` of the rate matching buffer.
    fn interleaved(&self, i: usize) -> usize {
        let block = self.n() / 32;
        SUB_BLOCKS[i / block] as usize * block + i % block
    }

    /// Positions in the code word of the transmitted bits, in order.
    #[cfg(test)]
    fn sent(&self) -> impl Iterator<Item = usize> + '_ {
        let n = self.n();
        let first = if self.matching() == Matching::Puncture { n - self.e } else { 0 };
        (0..self.e).map(move |i| self.interleaved((first + i) % n))
    }

    /// Position in the message of each information bit, in code word order.
    fn message_order(&self) -> impl Iterator<Item = usize> {
        let skip = K_MAX - self.k;
        INTERLEAVER.iter().filter_map(move |&p| (p as usize).checked_sub(skip))
    }

    /// Recovers the `k` bits from soft bits, positive ones meaning 0.
    ///
    /// Successive cancellation, the cheapest decoder there is. It always
    /// returns an answer; the checksum tells whether it is the right one.
    ///
    /// # Panics
    /// If `soft` does not hold `e` values or `bits` does not hold `k`.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn decode(&self, soft: &[i8], bits: &mut [u8]) {
        assert_eq!(soft.len(), self.e, "soft bits");
        assert_eq!(bits.len(), self.k, "message bits");
        let n = self.n();
        // Shortened bits are known to be 0, punctured ones not at all.
        let mut word = [ZERO; N_MAX / LANES];
        let mut add = |i: usize, v: i16| {
            let lane = &mut word[i / LANES].0[i % LANES];
            *lane = lane.saturating_add(v);
        };
        if self.matching() == Matching::Shorten {
            for i in self.e..n {
                add(self.interleaved(i), KNOWN);
            }
        }
        // The bits lie in 32 blocks, each in one piece.
        let size = n / 32;
        let mut at = if self.matching() == Matching::Puncture { n - self.e } else { 0 };
        let mut soft = soft;
        while !soft.is_empty() {
            let (part, rest) = soft.split_at((size - at % size).min(soft.len()));
            let start = self.interleaved(at);
            for (i, &v) in part.iter().enumerate() {
                add(start + i, v as i16);
            }
            at = (at + part.len()) % n;
            soft = rest;
        }

        let mut scratch = [ZERO; N_MAX / LANES];
        let mut signs = [ZERO; N_MAX / LANES];
        let blocks = n / LANES;
        self.cancel(0, &word[..blocks], &mut scratch[..blocks], &mut signs[..blocks]);
        // The bits put in are those of the code word, transformed back.
        let mut put = [0u8; N_MAX / LANES];
        for (put, signs) in put.iter_mut().zip(&signs) {
            *put = hard(&signs.0);
        }
        let mut half = 1;
        while half < blocks {
            for block in put[..blocks].chunks_exact_mut(2 * half) {
                let (a, b) = block.split_at_mut(half);
                a.iter_mut().zip(b).for_each(|(a, b)| *a ^= *b);
            }
            half *= 2;
        }
        let put = put.map(transform);
        for (i, to) in self.places().zip(self.message_order()) {
            bits[to] = put[i / LANES] >> (i % LANES) & 1;
        }
    }

    /// Decodes one stretch of the code word, which starts at byte `at` of
    /// [`info`](Self::info): `soft` in, the code word out in `signs`, as +1
    /// for 0 and -1 for 1. `scratch` is working space of the same length.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    fn cancel(&self, at: usize, soft: &[Lanes], scratch: &mut [Lanes], signs: &mut [Lanes]) {
        let end = at + soft.len();
        let count = (self.before[end] - self.before[at]) as usize;
        if count == 0 {
            signs.fill(Lanes([1; LANES]));
            return;
        }
        if count == soft.len() * LANES {
            // Every pattern is a code word, so take each bit as it is.
            for (signs, soft) in signs.iter_mut().zip(soft) {
                signs.0 = soft.0.map(sign);
            }
            return;
        }
        if count == 1 && self.info[end - 1] == 0x80 {
            // One bit, sent on all places.
            let sum: i32 = soft.iter().flat_map(|s| &s.0).map(|&v| v as i32).sum();
            signs.fill(Lanes([if sum < 0 { -1 } else { 1 }; LANES]));
            return;
        }
        if let ([soft], [signs]) = (soft, &mut *signs) {
            signs.0 = spread(small(&soft.0, self.info[at]));
            return;
        }
        let half = soft.len() / 2;
        let (a, b) = soft.split_at(half);
        let (here, below) = scratch.split_at_mut(half);
        let (signs_a, signs_b) = signs.split_at_mut(half);

        kernel::weaker(a, b, here);
        self.cancel(at, here, below, signs_a);
        kernel::combine(a, b, signs_a, here);
        self.cancel(at + half, here, below, signs_b);
        kernel::join(signs_a, signs_b);
    }

    /// Encodes `bits` into `sent`. The phone only decodes this code, so this
    /// is for tests.
    #[cfg(test)]
    pub fn encode(&self, bits: &[u8], sent: &mut [u8]) {
        let n = self.n();
        let mut word = vec![0u8; n];
        for (i, from) in self.places().zip(self.message_order()) {
            word[i] = bits[from];
        }
        encode(&mut word);
        for (i, out) in self.sent().zip(sent) {
            *out = word[i];
        }
    }
}

const KNOWN: i16 = 8192;
const ZERO: Lanes = Lanes([0; LANES]);

/// Decodes eight places with the information bits `info`. Returns the code
/// word, the first bit lowest.
fn small(soft: &[i16; LANES], info: u8) -> u8 {
    let v = soft.map(i32::from);
    match info {
        0 => 0,
        0x80 => {
            if v.iter().sum::<i32>() < 0 {
                0xff
            } else {
                0
            }
        }
        0xfe => parity(&v),
        0xff => hard(soft),
        _ => {
            let weaker = |i: usize| v[i].min(v[i + 4]).max(-v[i].max(v[i + 4]));
            let first = four(&core::array::from_fn(weaker), info & 15);
            let sum = |i: usize| if first >> i & 1 == 1 { v[i + 4] - v[i] } else { v[i + 4] + v[i] };
            let second = four(&core::array::from_fn(sum), info >> 4);
            (first ^ second) | second << 4
        }
    }
}

/// Decodes four places. Most sets of information bits come down to a few sums
/// that can be read off at once.
fn four(v: &[i32; 4], info: u8) -> u8 {
    let one = |x: i32| (x < 0) as u8;
    match info {
        0 => 0,
        0b1000 => 15 * one(v[0] + v[1] + v[2] + v[3]),
        0b1100 => (0b0101 * one(v[0] + v[2])) | (0b1010 * one(v[1] + v[3])),
        0b1010 => (0b0011 * one(v[0] + v[1])) | (0b1100 * one(v[2] + v[3])),
        0b1110 => parity(v),
        0b1111 => one(v[0]) | one(v[1]) << 1 | one(v[2]) << 2 | one(v[3]) << 3,
        _ => {
            let weaker = |i: usize| v[i].min(v[i + 2]).max(-v[i].max(v[i + 2]));
            let first = two([weaker(0), weaker(1)], info & 3);
            let sum = |i: usize| if first >> i & 1 == 1 { v[i + 2] - v[i] } else { v[i + 2] + v[i] };
            let second = two([sum(0), sum(1)], info >> 2);
            (first ^ second) | second << 2
        }
    }
}

fn two([a, b]: [i32; 2], info: u8) -> u8 {
    let one = |x: i32| (x < 0) as u8;
    match info {
        0 => 0,
        // The lower bit alone is on the first place only.
        1 => one(a),
        2 => 3 * one(a + b),
        _ => one(a) | one(b) << 1,
    }
}

/// Decodes a parity check over all places: if it fails, the weakest bit is
/// wrong.
fn parity<const N: usize>(v: &[i32; N]) -> u8 {
    let (mut word, mut odd, mut weakest, mut at) = (0, 0, i32::MAX, 0);
    for (i, &v) in v.iter().enumerate() {
        let bit = (v < 0) as u8;
        word |= bit << i;
        odd ^= bit;
        if v.abs() < weakest {
            (weakest, at) = (v.abs(), i);
        }
    }
    word ^ odd << at
}

/// The signs of eight values as bits, the first one lowest.
fn hard(soft: &[i16; LANES]) -> u8 {
    soft.iter().enumerate().fold(0, |word, (i, &v)| word | ((v < 0) as u8) << i)
}

fn spread(word: u8) -> [i16; LANES] {
    core::array::from_fn(|i| 1 - 2 * (word >> i & 1) as i16)
}

/// The polar transform of eight bits, which is its own inverse.
fn transform(x: u8) -> u8 {
    let x = x ^ (x >> 1 & 0x55);
    let x = x ^ (x >> 2 & 0x33);
    x ^ (x >> 4 & 0x0f)
}

#[inline(always)]
fn sign(v: i16) -> i16 {
    v >> 15 | 1
}

/// The polar transform of a whole word.
#[cfg(test)]
fn encode(bits: &mut [u8]) {
    let mut half = 1;
    while half < bits.len() {
        for block in bits.chunks_exact_mut(2 * half) {
            let (a, b) = block.split_at_mut(half);
            a.iter_mut().zip(b).for_each(|(a, b)| *a ^= *b);
        }
        half *= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn message(k: usize, seed: u32) -> Vec<u8> {
        (0..k as u32).map(|i| ((i + seed).wrapping_mul(2_654_435_761) >> 13 & 1) as u8).collect()
    }

    #[test]
    fn clean_bits_decode_at_every_size() {
        // The broadcast channel, then control messages with 1, 2, 4, 8 and 16 elements.
        for (k, e) in [(56, 864), (63, 108), (63, 216), (63, 432), (63, 864), (63, 1728), (140, 216), (36, 108)] {
            let code = Code::new(k, e).unwrap();
            let want = message(k, e as u32);
            let mut sent = vec![0; e];
            code.encode(&want, &mut sent);
            let soft: Vec<i8> = sent.iter().map(|&b| if b == 0 { 20 } else { -20 }).collect();
            let mut got = vec![0; k];
            code.decode(&soft, &mut got);
            assert_eq!(got, want, "k {k} e {e}");
        }
    }

    #[test]
    fn wrong_bits_are_corrected() {
        let code = Code::new(56, 864).unwrap();
        let want = message(56, 1);
        let mut sent = vec![0; 864];
        code.encode(&want, &mut sent);
        // One in six bits flipped, with nothing to show which.
        let soft: Vec<i8> =
            sent.iter().enumerate().map(|(i, &b)| if (b == 0) ^ (i * 7 % 6 == 0) { 20 } else { -20 }).collect();
        let mut got = vec![0; 56];
        code.decode(&soft, &mut got);
        assert_eq!(got, want);
    }

    #[test]
    fn sizes_outside_the_standard_are_refused() {
        assert!(Code::new(35, 108).is_none());
        assert!(Code::new(165, 864).is_none());
        assert!(Code::new(108, 108).is_none());
    }
}
