//! LDPC code of the data channels, base graph 2: TS 38.212 sections 5.2.2,
//! 5.3.2 and 5.4.2.
//!
//! Base graph 2 serves blocks of up to 3824 bits sent at moderate rates, in
//! one code block, which is all that version 1 uses.

use super::crc::crc16;
use super::kernel::{self, Bytes, Check};

mod tables {
    include!("ldpc_tables.rs");
}
use tables::{COLUMNS, ROWS, SHIFTS};

/// Largest lifting size supported: blocks of up to 3840 bits, the most of
/// base graph 2, which a cell of 10 MHz sends at its careful rates.
#[cfg(not(any(feature = "small-blocks", feature = "esp32s3")))]
pub const Z_MAX: usize = 384;
/// On the ESP32-S3: blocks of up to 2400 bits, all that its 5 MHz channel
/// needs.
#[cfg(all(feature = "esp32s3", not(feature = "small-blocks")))]
pub const Z_MAX: usize = 240;
/// With `small-blocks`: blocks of up to 1600 bits, which is all that a cell
/// of 5 MHz sends at its most careful rates, in two thirds of the memory.
#[cfg(feature = "small-blocks")]
pub const Z_MAX: usize = 160;
/// Most bits in a block, checksum included.
pub const K_MAX: usize = 10 * Z_MAX;
const COLUMNS_ALL: usize = 52;
/// Columns that carry the message.
const MESSAGE: usize = 10;
/// Columns that are never sent.
const HIDDEN: usize = 2;
const EDGES: usize = COLUMNS.len();
const DEGREE: usize = 10;
const STRIDE: usize = Z_MAX / 16;

/// Values of one column, as a ring: after its end comes a copy of its first
/// 16 values, and space for what vector units read beyond.
type Column = [Bytes; STRIDE + 2];

/// Which quarter of the code word a transmission starts from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Redundancy(u8);

impl Redundancy {
    /// The version of a first transmission.
    pub const FIRST: Self = Self(0);

    /// The number itself.
    pub const fn number(self) -> u8 {
        self.0
    }

    /// Versions 0 to 3.
    pub const fn new(version: u8) -> Option<Self> {
        if version < 4 {
            Some(Self(version))
        } else {
            None
        }
    }

    fn start(self, z: usize) -> usize {
        [0, 13, 25, 43][self.0 as usize] * z
    }
}

/// How blocks of `k` bits are lifted to the size of the code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Code {
    /// Bits of the message, checksum included.
    k: usize,
    z: usize,
    /// Set of shifts that belongs to `z`.
    set: usize,
}

impl Code {
    /// Bits of the code block, with those that only fill it up.
    pub(crate) fn block(&self) -> usize {
        MESSAGE * self.z
    }

    /// Works out the code for `k` bits, checksum included. `None` if the
    /// block is too large for this decoder.
    pub fn new(k: usize) -> Option<Self> {
        let used = match k {
            641.. => 10,
            561..=640 => 9,
            193..=560 => 8,
            _ => 6,
        };
        // Lifting sizes are 2, 3, 5, ... 15 times powers of two.
        let sizes = [2usize, 3, 5, 7, 9, 11, 13, 15].into_iter().enumerate();
        let sizes = sizes.flat_map(|(set, a)| (0..8).map(move |j| (a << j, set)));
        let (z, set) = sizes.filter(|&(z, _)| z <= Z_MAX && used * z >= k).min()?;
        Some(Self { k, z, set })
    }

    /// Edges of a row: index, column and shift.
    fn edges(self, row: usize) -> impl Iterator<Item = (usize, usize, usize)> {
        let edges = ROWS[row] as usize..ROWS[row + 1] as usize;
        edges.map(move |e| (e, COLUMNS[e] as usize, SHIFTS[e][self.set] as usize % self.z))
    }
}

/// Checks to try first. A block that arrived well needs no more, and the time
/// goes with their number.
const FEW: usize = 6;
/// Checks to try next: enough for most of the blocks that need more.
const SOME: usize = 14;

/// Soft bits of one block, and the memory to decode them (70 KB). Keeps what
/// earlier transmissions of the block brought.
pub struct Decoder {
    code: Code,
    /// Length of the rings. A multiple of the lifting size, with everything in
    /// it repeated, where that is less than a vector.
    span: usize,
    /// Rows worth decoding: the others only concern bits never received.
    rows: usize,
    soft: [Column; COLUMNS_ALL],
    /// Place in the column that each ring starts with.
    turned: [u8; COLUMNS_ALL],
    /// The first transmission, if there was one.
    sent: Option<Redundancy>,
    /// Something from an earlier transmission is there to be added to.
    resumed: bool,
    decoded: bool,
    messages: [[Bytes; STRIDE]; EDGES],
    /// Working space for one row.
    rest: [[Bytes; STRIDE]; DEGREE],
    checks: [Check; STRIDE],
    bits: [Bytes; K_MAX / 16 + 2],
    /// For blocks with each number of rows: which of the three tries, with
    /// more checks each, the last one needed. The next one starts there.
    needed: [u8; 43],
    /// Blocks decoded, to try with fewer checks again now and then.
    count: u8,
}

/// Soft bits of a block that could not be decoded (13 KB).
pub struct Kept {
    code: Option<Code>,
    rows: usize,
    quality: u32,
    soft: [[Bytes; STRIDE]; COLUMNS_ALL],
}

impl Kept {
    /// Nothing.
    pub const fn new() -> Self {
        Self { code: None, rows: 0, quality: 0, soft: [[Bytes::ZERO; STRIDE]; COLUMNS_ALL] }
    }

    /// Forgets what is in it.
    pub fn clear(&mut self) {
        self.code = None;
    }
}

impl Default for Kept {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    /// Memory without a block in it.
    pub const fn new() -> Self {
        // All zero, so that it takes no room in a program's image.
        // `start` sets what has to be something else.
        Self {
            code: Code { k: 0, z: 0, set: 0 },
            span: 0,
            rows: 0,
            soft: [[Bytes::ZERO; STRIDE + 2]; COLUMNS_ALL],
            turned: [0; COLUMNS_ALL],
            sent: None,
            resumed: false,
            decoded: false,
            messages: [[Bytes::ZERO; STRIDE]; EDGES],
            rest: [[Bytes::ZERO; STRIDE]; DEGREE],
            checks: [Check { first: Bytes::ZERO, second: Bytes::ZERO, sign: Bytes::ZERO }; STRIDE],
            bits: [Bytes::ZERO; K_MAX / 16 + 2],
            needed: [0; 43],
            count: 0,
        }
    }

    /// Forgets everything and gets ready for a new block.
    pub fn start(&mut self, code: Code) {
        self.code = code;
        self.span = code.z * 16usize.div_ceil(code.z);
        self.rows = 4;
        self.turned = [0; COLUMNS_ALL];
        (self.sent, self.resumed, self.decoded) = (None, false, false);
        for column in &mut self.soft {
            column[..self.span / 16 + 2].fill(Bytes::ZERO);
        }
        // Filler bits are known to be 0.
        let mut at = code.k;
        while at < MESSAGE * code.z {
            let column = at / code.z;
            kernel::flat_mut(&mut self.soft[column])[at % code.z..code.z].fill(i8::MAX);
            at = (column + 1) * code.z;
        }
    }

    /// Adds a piece of the soft bits of one transmission, the first of which is
    /// bit number `from`; positive ones mean 0.
    ///
    /// # Panics
    /// If called after [`decode`](Self::decode) without a new start.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn add(&mut self, version: Redundancy, from: usize, piece: &[i8]) {
        assert!(!self.decoded, "already decoded");
        let Code { k, z, .. } = self.code;
        // Places go round, and leave out the fillers.
        let (first, fillers) = (HIDDEN * z, MESSAGE * z - k);
        let start = first + version.start(z);
        let start = if start >= MESSAGE * z { start - fillers } else { start.min(k) };
        let round = COLUMNS_ALL * z - first - fillers;
        let mut at = first + (start - first + from) % round;
        if at >= k {
            at += fillers;
        }
        let mut piece = piece;
        while !piece.is_empty() {
            let (column, i) = (at / z, at % z);
            let end = if at < k { k.min((column + 1) * z) } else { (column + 1) * z };
            let (part, rest) = piece.split_at((end - at).min(piece.len()));
            let to = &mut kernel::flat_mut(&mut self.soft[column])[i..i + part.len()];
            // In the first round of the first transmission nothing is there yet.
            if !self.resumed && self.sent.is_none_or(|v| v == version) && from + piece.len() <= round {
                to.copy_from_slice(part);
            } else {
                to.iter_mut().zip(part).for_each(|(to, &v)| *to = to.saturating_add(v));
            }
            self.rows = self.rows.max((column + 1).saturating_sub(MESSAGE));
            at = match at + part.len() {
                at if at == k => MESSAGE * z,
                at if at == COLUMNS_ALL * z => first,
                at => at,
            };
            piece = rest;
        }
        self.sent.get_or_insert(version);
    }

    /// Saves the soft bits for when the block is sent again. `quality` is
    /// handed back by [`resume`](Self::resume).
    ///
    /// # Panics
    /// If called after [`decode`](Self::decode).
    pub fn keep(&self, kept: &mut Kept, quality: u32) {
        assert!(!self.decoded, "already decoded");
        kept.code = Some(self.code);
        kept.rows = self.rows;
        kept.quality = quality;
        for (to, from) in kept.soft.iter_mut().zip(&self.soft).take(MESSAGE + self.rows) {
            to.copy_from_slice(&from[..STRIDE]);
        }
    }

    /// After [`start`](Self::start): goes on with what was kept of the same
    /// block. `weight` gets the quality of that and says, from 0 to 64, how
    /// much it counts against what is about to be added. False if nothing
    /// fitting was kept.
    pub fn resume(&mut self, kept: &Kept, weight: impl FnOnce(u32) -> i8) -> bool {
        if kept.code != Some(self.code) {
            return false;
        }
        let weight = weight(kept.quality);
        self.rows = kept.rows;
        self.resumed = true;
        let z = self.code.z;
        let columns = MESSAGE + kept.rows;
        for (c, (to, from)) in self.soft.iter_mut().zip(&kept.soft).take(columns).enumerate() {
            // Not the fillers, which are certain.
            let known = if c < MESSAGE { self.code.k.saturating_sub(c * z).min(z) } else { z };
            let mut all = *from;
            if weight < 64 {
                kernel::weigh(&mut all, weight);
            }
            kernel::flat_mut(to)[..known].copy_from_slice(&kernel::flat(&all)[..known]);
        }
        true
    }

    /// Decodes into `bytes`, which is as long as the block with its checksum.
    /// Returns whether the checksum matches. Goes over the checks at most
    /// `rounds` times.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn decode(&mut self, rounds: usize, bytes: &mut [u8]) -> bool {
        let blocks = self.span.div_ceil(16);
        self.decoded = true;
        for column in &mut self.soft[..MESSAGE + self.rows] {
            let ring = kernel::flat_mut(column);
            for from in (self.code.z..self.span).step_by(self.code.z) {
                ring.copy_within(0..self.code.z, from);
            }
            close(column, self.span);
        }
        let mut ready = 0;
        let mut went = 0;
        // Blocks like the last one usually need what that one needed, so the
        // tries with fewer checks are left out, but for one in sixteen: it
        // may have got better.
        self.count = self.count.wrapping_add(1);
        let kind = self.rows.min(42);
        let first = (self.needed[kind] as usize).saturating_sub((self.count % 16 == 0) as usize);
        let tries = [(FEW.min(self.rows), 2), (SOME.min(self.rows), 2), (self.rows, rounds)];
        for (i, (rows, rounds)) in tries.into_iter().enumerate().skip(first) {
            for edge in ROWS[ready]..ROWS[rows] {
                self.messages[edge as usize][..blocks].fill(Bytes::ZERO);
            }
            ready = rows;
            for _ in 0..rounds {
                (0..rows).for_each(|row| self.row(row, blocks));
                self.hard_bits(bytes);
                went += 1;
                if crc16(bytes) == 0 {
                    // For the trace: times round, rows there are, and the
                    // version it began with.
                    let version = self.sent.map_or(0, |v| (v != Redundancy::FIRST) as u32);
                    crate::ue::tally::mark(b'm', went | (self.rows as u32).min(15) << 4);
                    crate::ue::tally::rounds(went, self.rows as u32, version);
                    self.needed[kind] = i as u8;
                    return true;
                }
            }
        }
        false
    }

    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    fn row(&mut self, row: usize, blocks: usize) {
        let z = self.code.z;
        let mut turned = [Bytes::ZERO; STRIDE];
        let (turned, checks) = (&mut turned[..blocks], &mut self.checks[..blocks]);
        checks.fill(Check::START);
        for ((edge, column, shift), rest) in self.code.edges(row).zip(&mut self.rest) {
            // From how the ring lies now to how this check needs it. It then
            // stays that way.
            let by = shift + z - self.turned[column] as usize;
            kernel::rotate(&self.soft[column], self.span, if by >= z { by - z } else { by }, turned);
            kernel::gather(turned, &self.messages[edge], rest, checks);
        }
        for ((edge, column, shift), rest) in self.code.edges(row).zip(&self.rest) {
            let soft = &mut self.soft[column];
            kernel::scatter(rest, checks, &mut self.messages[edge], &mut soft[..blocks]);
            close(soft, self.span);
            self.turned[column] = shift as u8;
        }
    }

    /// Packs the decoded bits into `bytes`.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    fn hard_bits(&mut self, bytes: &mut [u8]) {
        let Code { z, .. } = self.code;
        let bits = kernel::flat_mut(&mut self.bits);
        for (column, (soft, &turned)) in self.soft[..MESSAGE].iter().zip(&self.turned).enumerate() {
            let ring = &kernel::flat(soft)[..z];
            let (end, start) = ring.split_at((z - turned as usize) % z);
            let to = &mut bits[column * z..(column + 1) * z];
            to[..start.len()].copy_from_slice(start);
            to[start.len()..].copy_from_slice(end);
        }
        for (byte, eight) in bytes.iter_mut().zip(bits.chunks_exact(8)) {
            // Moves the sign bits of four values next to each other.
            let four = |v: &[i8]| {
                let word = u32::from_le_bytes([v[0] as u8, v[1] as u8, v[2] as u8, v[3] as u8]);
                (((word >> 7) & 0x0101_0101).wrapping_mul(0x0804_0201) >> 24) as u8 & 15
            };
            *byte = four(eight) << 4 | four(&eight[4..]);
        }
    }
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Writes the copy of the first values after the end of a ring. Inlined
/// everywhere but on the ESP32-S3, where it lives in fast memory of its own.
#[cfg_attr(not(all(feature = "esp32s3", target_arch = "xtensa")), inline(always))]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
#[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
fn close(column: &mut Column, span: usize) {
    if span % 16 == 0 {
        column[span / 16] = column[0];
    } else {
        kernel::flat_mut(column).copy_within(0..16, span);
    }
}

/// Bits of one column, lowest first, and all of them once more, so that any
/// rotation can be read in one go.
type Ring = [u32; 2 * Z_MAX / 32 + 2];

/// Memory to encode in (3 KB).
pub struct Word([Ring; COLUMNS_ALL]);

impl Word {
    /// Memory with nothing in it.
    pub const fn new() -> Self {
        Self([[0; 2 * Z_MAX / 32 + 2]; COLUMNS_ALL])
    }
}

impl Default for Word {
    fn default() -> Self {
        Self::new()
    }
}

/// Bits of one column, once.
type Half = [u32; Z_MAX.div_ceil(32)];

/// Adds the first `z` bits of `ring` from bit `shift` on to `sum`.
fn add_turned(sum: &mut Half, ring: &Ring, shift: usize, z: usize) {
    kernel::add_shifted(&mut sum[..z.div_ceil(32)], &ring[shift / 32..], shift as u32 % 32);
}

/// Makes a ring of the first `z` bits of `half`.
fn ring(mut half: Half, z: usize) -> Ring {
    if z % 32 > 0 {
        half[z / 32] &= (1 << (z % 32)) - 1;
    }
    let mut ring = [0; 2 * Z_MAX / 32 + 2];
    for (i, &v) in half[..z.div_ceil(32)].iter().enumerate() {
        ring[i] |= v;
        let (to, bits) = (i + z / 32, z % 32);
        ring[to] |= v << bits;
        ring[to + 1] |= v >> 1 >> (31 - bits);
    }
    ring
}

/// Words that hold a message, and one more.
const MESSAGE_WORDS: usize = K_MAX / 32 + 2;

/// Encodes `message`, whole bytes with their checksum, into `count` bits. These
/// go into `sent`, the first one lowest.
///
/// # Panics
/// If `sent` is too short.
pub fn encode(code: Code, message: &[u8], version: Redundancy, count: usize, sent: &mut [u32], word: &mut Word) {
    let z = code.z;
    let word = &mut word.0;
    // Messages have the highest bit first.
    let mut bits = [0u32; MESSAGE_WORDS];
    for (word, b) in bits.iter_mut().zip(message.chunks(4)) {
        let mut four = [0; 4];
        four[..b.len()].copy_from_slice(b);
        *word = u32::from_be_bytes(four).reverse_bits();
    }
    for (c, column) in word[..MESSAGE].iter_mut().enumerate() {
        let mut half = Half::default();
        let from = c * z;
        if let Some(bits) = bits.get(from / 32..).filter(|b| b.len() > z.div_ceil(32)) {
            kernel::add_shifted(&mut half[..z.div_ceil(32)], bits, from as u32 % 32);
        }
        *column = ring(half, z);
    }

    // Adds the known columns of a row.
    let add = |sum: &mut Half, word: &[Ring], row: usize, known: usize| {
        code.edges(row).filter(|e| e.1 < known).for_each(|(_, column, shift)| add_turned(sum, &word[column], shift, z));
    };
    // In the sum of the first four rows all parity columns but the first
    // cancel out, and of its three entries two are equal.
    let entry = |row: usize| code.edges(row).find(|e| e.1 == MESSAGE).map_or(0, |e| e.2);
    let single = if entry(0) == entry(2) {
        entry(3)
    } else if entry(0) == entry(3) {
        entry(2)
    } else {
        entry(0)
    };
    let mut sum = Half::default();
    (0..4).for_each(|row| add(&mut sum, word, row, MESSAGE));
    let mut first = Half::default();
    add_turned(&mut first, &ring(sum, z), (z - single) % z, z);
    word[MESSAGE] = ring(first, z);
    // Every further row brings one new column, with shift 0.
    for (row, column) in [(0, 11), (1, 12), (2, 13)].into_iter().chain((4..42).map(|r| (r, r + MESSAGE))) {
        let mut sum = Half::default();
        add(&mut sum, word, row, column);
        word[column] = ring(sum, z);
    }
    let mut column = HIDDEN + version.start(z) / z;
    let mut at = 0;
    sent[..count.div_ceil(32)].fill(0);
    while at < count {
        // Filler bits between the message and the end of its columns are not
        // sent.
        let used = if column < MESSAGE { code.k.saturating_sub(column * z).min(z) } else { z };
        let length = used.min(count - at);
        for i in (0..length).step_by(32) {
            let bits = word[column][i / 32] & (u32::MAX >> 32usize.saturating_sub(length - i));
            let (to, shift) = ((at + i) / 32, (at + i) % 32);
            sent[to] |= bits << shift;
            let over = bits >> 1 >> (31 - shift);
            if over != 0 {
                sent[to + 1] |= over;
            }
        }
        at += length;
        column = if column + 1 == COLUMNS_ALL { HIDDEN } else { column + 1 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A message of `k` bits that ends in its checksum.
    fn message(k: usize, seed: u32) -> Vec<u8> {
        let bytes = k as u32 / 8 - 2;
        let mut bytes: Vec<u8> = (0..bytes).map(|i| ((i + seed).wrapping_mul(2_654_435_761) >> 17) as u8).collect();
        bytes.extend(crc16(&bytes).to_be_bytes());
        bytes
    }

    fn send(message: &[u8], e: usize, version: u8) -> Vec<i8> {
        let mut sent = vec![0; e.div_ceil(32)];
        let code = Code::new(8 * message.len()).unwrap();
        encode(code, message, Redundancy(version), e, &mut sent, &mut Word::new());
        (0..e).map(|i| if sent[i / 32] >> (i % 32) & 1 == 0 { 16 } else { -16 }).collect()
    }

    fn receive(message: &[u8], transmissions: &[(u8, &[i8])]) -> bool {
        let mut decoder = Box::new(Decoder::new());
        decoder.start(Code::new(8 * message.len()).unwrap());
        for &(version, soft) in transmissions {
            // In pieces, and not in order, as they come from the radio.
            let half = soft.len().div_ceil(2);
            for (i, piece) in soft[..half].chunks(217).enumerate() {
                decoder.add(Redundancy(version), 217 * i, piece);
                let second = half + 217 * i;
                decoder.add(Redundancy(version), second, &soft[second..(second + 217).min(soft.len())]);
            }
        }
        let mut got = vec![0; message.len()];
        decoder.decode(20, &mut got) && got == message
    }

    #[test]
    fn every_lifting_size_decodes_at_every_length() {
        let mut seen = std::collections::BTreeSet::new();
        for k in (40..=K_MAX).step_by(8) {
            let code = Code::new(k).unwrap();
            if seen.insert(code.z) {
                let message = message(k, 0);
                // Barely enough, the whole word, and more than once round.
                for e in [2 * k, 50 * code.z, 130 * code.z + 10] {
                    assert!(receive(&message, &[(0, &send(&message, e, 0))]), "{code:?} {e}");
                }
            }
        }
        assert_eq!((seen.first(), seen.last()), (Some(&7), Some(&Z_MAX)));
    }

    #[test]
    fn errors_are_corrected() {
        for (k, e) in [(1_000, 3_000), (88, 432), (752, 3_888)] {
            let message = message(k, 1);
            let mut soft = send(&message, e, 0);
            soft.iter_mut().step_by(14).for_each(|v| *v = -*v);
            assert!(receive(&message, &[(0, &soft)]), "{k} {e}");
        }
    }

    #[test]
    fn transmissions_add_up() {
        // Neither says enough by itself.
        let message = message(1_000, 2);
        let (a, b) = (send(&message, 950, 0), send(&message, 950, 2));
        assert!(!receive(&message, &[(0, &a)]));
        assert!(!receive(&message, &[(2, &b)]));
        assert!(receive(&message, &[(0, &a), (2, &b)]));
    }

    #[test]
    fn blocks_that_do_not_fit_are_refused() {
        assert!(Code::new(K_MAX).is_some());
        assert!(Code::new(K_MAX + 1).is_none());
    }
}
