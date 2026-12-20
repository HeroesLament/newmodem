//! Downlink data channel: TS 38.211 section 7.3.1 and TS 38.214 section 5.1.

use super::gold::Gold;
use super::grid::{descramble, signs, soft_shift, symbol_start, Row, Slot, Span};
use super::kernel::{self, Bytes, Lanes};
use super::ldpc::{Code, Decoder, Kept, Redundancy};
use super::math::angle;
use super::pbch::DmrsPosition;
use super::pdcch::{Announcement, Region, Rnti, REGION_BLOCKS};
use super::track::{Measured, Miss};
use super::waveform::MAX_BLOCKS;
use super::{parts, vectors, vectors_mut, Waveform, EARLY};
use crate::radio::Sample;

/// Rounds of decoding with all checks before giving up. More would seldom
/// help, take longer than there is, and the block is sent again anyway.
const ROUNDS: usize = 5;
/// Most bytes in a block, checksum included.
pub const BYTES_MAX: usize = super::ldpc::K_MAX / 8;

/// A data block to be received.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    place: Announcement,
    span: Span,
    /// Bits of the message, without checksum.
    size: usize,
    version: Redundancy,
}

/// The symbols that row `time` stands for as long as the cell has not told its
/// own: TS 38.214, table 5.1.2.1.1-2, the rows with mapping type A.
pub fn default_span(time: u8, dmrs_position: DmrsPosition) -> Option<Span> {
    let late = dmrs_position == DmrsPosition::Symbol3;
    let (start, symbols) = match time {
        0 => (2, 12),
        1 => (2, 10),
        2 => (2, 9),
        3 => (2, 7),
        4 => (2, 5),
        11 => (1, 13),
        12 => (1, 6),
        13 => (2, 4),
        _ => return None,
    };
    Some(if late && time < 5 { Span { start: start + 1, symbols: symbols - 1 } } else { Span { start, symbols } })
}

/// Reference symbols of a block, with two additional ones where they fit. The
/// basic formats of the control channel, the only ones used here, always mean
/// this, whatever the cell has set (TS 38.214, sections 5.1.6.2 and 6.2.2).
pub(crate) fn pilot_symbols(span: Span, position: DmrsPosition) -> impl Iterator<Item = usize> + Clone {
    let first = if position == DmrsPosition::Symbol2 { 2 } else { 3 };
    let more: &[usize] = match span.start + span.symbols {
        13.. => &[7, 11],
        10..=12 => &[6, 9],
        8..=9 => &[7],
        _ => &[],
    };
    core::iter::once(first).chain(more.iter().copied())
}

/// Bits of the message in a block of `blocks` resource blocks by `symbols`
/// with data, at `rate` / 1024 (TS 38.214, section 5.1.3.2). `None` if it is
/// longer than this phone can do.
pub(crate) fn block_size(blocks: usize, symbols: usize, rate: usize) -> Option<usize> {
    let subcarriers = (12 * symbols).min(156) * blocks;
    let information = subcarriers * rate * 2 / 1024;
    let step = 1 << (information.max(1).ilog2().saturating_sub(6)).max(3);
    let rounded = (information / step * step).max(24);
    let size = *SIZES.iter().find(|&&s| s as usize >= rounded)? as usize;
    (size + 16 <= super::ldpc::K_MAX).then_some(size)
}

impl Block {
    /// Works out how the announced block is sent. `None` for what version 1
    /// does not know: more than QPSK, or longer than one code block.
    pub fn new(place: Announcement, region: &Region, span: Span) -> Option<Self> {
        if place.spread && region.channel != REGION_BLOCKS {
            return None;
        }
        let rate = *RATES.get(place.rate as usize)? as usize;
        let pilots = pilot_symbols(span, region.dmrs_position).count();
        let size = block_size(place.blocks, span.symbols.checked_sub(pilots)?, rate)?;
        Some(Self { place, span, size, version: Redundancy::new(place.version)? })
    }

    /// Bytes of the message.
    pub fn bytes(&self) -> usize {
        self.size / 8
    }

    /// True if the block is sent on block `b` of the region.
    fn holds(&self, b: usize) -> bool {
        let place = &self.place;
        let virtual_block = if place.spread {
            // Pairs of blocks are dealt out in two rows; the last one stays.
            let pairs = REGION_BLOCKS / 2;
            let pair = b / 2;
            let from = if pair == pairs - 1 { pair } else { pair % (pairs / 2) * 2 + pair / (pairs / 2) };
            2 * from + b % 2
        } else {
            b
        };
        (place.first_block..place.first_block + place.blocks).contains(&virtual_block)
    }

    /// Receives the block from slot `number`, whose symbols are in `slot`.
    /// If the checksum matches, the message is in `message`, and the result
    /// tells how far off the receiver was.
    /// Adds to what is in `kept` from earlier transmissions of the same block,
    /// and leaves there what to add the next one to.
    ///
    /// # Panics
    /// If `message` is shorter than [`bytes`](Self::bytes).
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn receive(
        &self,
        slot: &Slot,
        number: usize,
        region: &Region,
        rnti: Rnti,
        decoder: &mut Decoder,
        kept: &mut Kept,
        message: &mut [u8],
    ) -> Option<Miss> {
        let code = Code::new(self.size + 16)?;
        let id = region.pci().get() as u32;
        let pilots = pilot_symbols(self.span, region.dmrs_position);
        // The sequence starts with the region for system information, else
        // with the channel.
        let skip = if rnti == Rnti::SYSTEM { 0 } else { region.first() };
        let data = (self.span.start..self.span.start + self.span.symbols).filter(|l| !pilots.clone().any(|p| p == *l));
        let blocks = (0..region.channel).filter(|&b| self.holds(b)).fold(0 as Mask, |all, b| all | 1 << b);

        // Blocks in a row can be read where they are.
        let together = !self.place.spread;
        let from = region.first() / 4 + 3 * self.place.first_block;
        let in_place = from..from + 3 * self.place.blocks;

        decoder.start(code);
        let per_symbol = 24 * self.place.blocks;
        let half = data.clone().count() * per_symbol / 2;
        let mut sequence = Gold::new(((rnti.0 as u32) << 15) + id);
        let mut sent = 0;
        let channels: [Option<(usize, Channel)>; 3] = {
            let mut places = pilots.clone();
            core::array::from_fn(|_| {
                let l = places.next()?;
                Some((l, Channel::new(slot.row(l), region.first(), blocks, signs(number, l, id, skip))))
            })
        };
        crate::ue::tally::mark(b'c', 0);
        let mut gathered = Row::ZERO;
        // One vector more than needed, as the last steps work on two at once.
        let mut soft = [Bytes::ZERO; 24 * MAX_BLOCKS / 16 + 2];
        let (mut first, mut second) = ([Bytes::ZERO; SPLIT], [Bytes::ZERO; SPLIT]);
        let mut demap = |l: usize, soft: &mut [Bytes]| {
            let (near, channel) = best(&channels, l)?;
            let row = slot.row(l);
            let y: &[Lanes] = if together {
                &row.lanes()[in_place.clone()]
            } else {
                gather(row, region.first(), blocks, &mut gathered);
                &gathered.lanes()[..]
            };
            let shift = soft_shift(channel.power) as i32 + slot.row(near).halvings as i32 - row.halvings as i32;
            // What a soft bit is without noise, if nothing changed since.
            let right = (channel.power >> soft_shift(channel.power)) as i32;
            // A half vector at the end is made from a whole one.
            let whole = y.len().min(channel.row.lanes().len()).min(3 * self.place.blocks + 1) / 2;
            kernel::demap(y, channel.row.lanes(), shift.max(0) as u32, &mut soft[..whole]);
            if 2 * whole < 3 * self.place.blocks {
                let last = 2 * whole;
                let (y, h) = ([y[last], y[last]], [channel.row.lanes()[last]; 2]);
                kernel::demap(&y, &h, shift.max(0) as u32, &mut soft[whole..whole + 1]);
            }
            Some(right)
        };
        // Someone else's packet covers some symbols, or a part of them. How
        // noisy each piece is decides how much its bits count.
        let vectors = per_symbol.div_ceil(16);
        let mut noise = [[0u32; PIECES]; super::grid::SYMBOLS];
        let mut least = NOTHING;
        for l in data.clone() {
            let Some(right) = demap(l, &mut soft) else { continue };
            for (noise, piece) in noise[l].iter_mut().zip(soft[..vectors].chunks(PIECE)) {
                *noise = noise_of(piece, right);
                least = least.min(*noise);
            }
        }
        crate::ue::tally::mark(b'n', 0);
        // An earlier transmission may have been clearer, or less so.
        let mut reference = least;
        decoder.resume(kept, |before| {
            reference = least.min(before);
            (WHOLE * reference / before.max(1)) as i8
        });
        for l in data {
            demap(l, &mut soft);
            for (&noise, piece) in noise[l].iter().zip(soft[..vectors].chunks_mut(PIECE)) {
                let weight = (WHOLE * reference / noise.max(1)).min(WHOLE);
                if weight < WHOLE {
                    kernel::weigh(piece, weight as i8);
                }
            }
            descramble(&mut soft, per_symbol, &mut sequence);
            // The first bits of all subcarriers are sent before the second.
            let pairs = per_symbol.div_ceil(32);
            kernel::split(&soft[..2 * pairs], &mut first[..pairs], &mut second[..pairs]);
            decoder.add(self.version, sent, &kernel::flat(&first)[..per_symbol / 2]);
            decoder.add(self.version, half + sent, &kernel::flat(&second)[..per_symbol / 2]);
            sent += per_symbol / 2;
        }

        let mut coded = [0; BYTES_MAX];
        let coded = &mut coded[..self.bytes() + 2];
        decoder.keep(kept, reference);
        let good = decoder.decode(ROUNDS, coded);
        crate::ue::tally::mark(b'l', good as u32);
        if good {
            kept.clear();
        }
        message[..self.bytes()].copy_from_slice(&coded[..self.bytes()]);
        good.then(|| miss(&channels, self.place.blocks, region.wave))
    }
}

/// How far the receiver was off, from what the channel did over the reference
/// symbols of a block, and over its subcarriers. `None` if interference covered
/// them all; the block may have been read with help of earlier ones.
// Once for each block read, so it stays out of the fast memory that
// [`Block::receive`] is kept in on the ESP32-S3.
#[inline(never)]
fn miss(channels: &[Option<(usize, Channel)>; 3], blocks: usize, wave: Waveform) -> Miss {
    let wave = wave.fixed();
    let used = 12 * blocks;
    // Noise against signal, in 256ths.
    let noise = |c: &Channel| ((c.noise << 8) / c.power.max(1)) as i64;
    let mut clear = channels.iter().flatten().filter(|(_, c)| noise(c) < 64);
    let Some(first) = clear.next() else { return Miss::default() };

    // Sums of products of what two references have seen. Those are less than
    // 2^15 in size, and there are at most 150.
    let product = |sum: (i32, i32), a: Sample, b: Sample| {
        let (ar, ai, br, bi) = (a.re as i32 >> 1, a.im as i32 >> 1, b.re as i32 >> 1, b.im as i32 >> 1);
        (sum.0 + ((ar * br + ai * bi) >> 8), sum.1 + ((ai * br - ar * bi) >> 8))
    };
    // From one reference to the next, two subcarriers on.
    let delay = |c: &Channel| {
        let mut sum = (0, 0);
        for block in c.row.0[..used].chunks_exact(12) {
            for k in (0..10).step_by(2) {
                sum = product(sum, block[k + 2], block[k]);
            }
        }
        // A whole turn would be half a symbol.
        (angle(sum.0 as i64, sum.1 as i64) as i64 * (wave.fft() as i64 * 128)) >> 32
    };
    let blocks = blocks as i64;
    // In a block the noise of the references between cancels, but for its
    // square. A radian is 41 samples.
    let spread = |c: &Channel| 1_660 * (10 * noise(c) + noise(c) * noise(c) / 10) / (256 * blocks);
    let (mut late, mut spreads, mut symbols) = (delay(&first.1), spread(&first.1), 1);

    // From one reference symbol to the next.
    let (mut before, mut turns) = (first, 0);
    for next in clear {
        let mut sum = (0, 0);
        for (a, b) in before.1.row.0[..used].chunks_exact(2).zip(next.1.row.0.chunks_exact(2)) {
            sum = product(sum, b[0], a[0]);
        }
        turns += angle(sum.0 as i64, sum.1 as i64) as i64;
        late += delay(&next.1);
        spreads += spread(&next.1);
        symbols += 1;
        before = next;
    }
    let time = (symbol_start(wave, before.0) - symbol_start(wave, first.0)) as i64;
    let frequency = (time > 0).then(|| {
        // Hertz for a radian.
        let rate = wave.sample_rate_hz() as i64;
        let radian = rate * 100 / 628 / time;
        Measured {
            value: ((turns / time * (rate / 256)) >> 20) as i32,
            variance: ((noise(&first.1) + noise(&before.1)) * radian * radian / (12 * blocks)) as i32,
        }
    });
    // The recording is meant to start that much early.
    let late = (late / symbols) as i32 + EARLY as i32 * 256;
    Miss { frequency, late: Some(Measured { value: late, variance: (spreads / (symbols * symbols)) as i32 }) }
}

/// Vectors of soft bits whose noise is measured together: 32 subcarriers.
const PIECE: usize = 4;
const PIECES: usize = (24 * MAX_BLOCKS).div_ceil(16 * PIECE);
/// The weight of the least noisy bits.
const WHOLE: u32 = 64;
/// Noise of bits that tell nothing.
const NOTHING: u32 = 1 << 20;

/// Noise in soft bits that would be `right` or its negative without any, in
/// 256ths of the signal's power. Not less than a 16th, as that is good enough.
fn noise_of(soft: &[Bytes], right: i32) -> u32 {
    let mean = kernel::power(soft) / (16 * soft.len() as u32);
    let signal = (right * right) as u32;
    (mean.saturating_sub(signal) << 8).checked_div(signal).unwrap_or(NOTHING).clamp(16, NOTHING)
}

/// The channel to use for symbol `l`: from a reference symbol close by, unless
/// that was noisy.
fn best(channels: &[Option<(usize, Channel)>], l: usize) -> Option<(usize, &Channel)> {
    let cost = |(p, channel): &(usize, Channel)| {
        // What is left of the frequency error turns the channel by up to 0.1
        // in each symbol.
        let away = p.abs_diff(l) as u32;
        (channel.noise << 8).checked_div(channel.power).unwrap_or(u32::MAX >> 1) + 2 * away * away
    };
    channels.iter().flatten().min_by_key(|c| cost(c)).map(|(p, c)| (*p, c))
}

/// Puts the subcarriers of `blocks`, one bit for each, next to each other.
fn gather(row: &Row, first: usize, blocks: Mask, out: &mut Row) {
    let used = (0..MAX_BLOCKS).filter(|b| blocks >> b & 1 == 1);
    for (to, b) in out.0.chunks_exact_mut(12).zip(used) {
        to.copy_from_slice(&row.0[first + 12 * b..first + 12 * b + 12]);
    }
}

/// The channel at the subcarriers of a data block, next to each other.
struct Channel {
    row: Row,
    /// Mean power at the reference subcarriers.
    power: u32,
    /// Mean power of the noise in it.
    noise: u32,
}

impl Channel {
    /// Works it out from a reference symbol. The references are the even
    /// subcarriers; what lies between gets the mean of its neighbours.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    fn new(row: &Row, first: usize, blocks: Mask, signs: [u8; PILOTS / 4]) -> Self {
        // The sequence covers the whole region, used or not.
        let mut pilots = Pilots([Sample::ZERO; PILOTS + 4]);
        let places = row.0[first..].chunks_exact(2);
        pilots.0.iter_mut().zip(places).for_each(|(p, y)| *p = y[0]);
        kernel::unsign(vectors_mut(&mut pilots.0), &signs);

        let mut out = Row::ZERO;
        let (mut power, mut count) = (0, 0);
        let mut rough = 0u64;
        let used = (0..MAX_BLOCKS).filter(|b| blocks >> b & 1 == 1);
        for (out, b) in out.0.chunks_exact_mut(12).zip(used) {
            let pilots = &pilots.0[6 * b..6 * b + 6];
            for (i, two) in out.chunks_exact_mut(2).enumerate() {
                let (a, b) = (pilots[i], pilots[(i + 1).min(5)]);
                let mean = |a: i16, b: i16| ((a as i32 + b as i32) >> 1) as i16;
                two[0] = a;
                two[1] = Sample::new(mean(a.re, b.re), mean(a.im, b.im));
            }
            // Neighbours see the same channel, so that they differ by noise.
            for two in pilots.windows(2) {
                let (re, im) = (two[1].re as i32 - two[0].re as i32, two[1].im as i32 - two[0].im as i32);
                rough += (re * re) as u64 + (im * im) as u64;
            }
            count += 12;
        }
        if count > 0 {
            // The means are as good as the references here.
            // The kernel may read a little past what it compares, so the last
            // few of the whole channel are left out.
            let used = count.min(out.0.len() - 4);
            power = kernel::correlate(parts(&out.0), vectors(&out.0[..used]), 6) as u32 / used as u32;
        }
        // Five differences in each block, of two noises each.
        let noise = if count > 0 { (rough / (count as u64 / 12 * 10)) as u32 } else { 0 };
        Self { row: out, power: power << 6, noise }
    }
}

/// Reference subcarriers of the channel in one symbol, in whole vectors.
const PILOTS: usize = (6 * MAX_BLOCKS).next_multiple_of(4);

#[repr(align(16))]
struct Pilots([Sample; PILOTS + 4]);

/// Vectors for half the soft bits of one symbol.
const SPLIT: usize = (24 * MAX_BLOCKS).div_ceil(32);

/// The blocks of a data block, one bit for each. As narrow as the build
/// allows: 64-bit numbers are slow on the ESP32-S3.
#[cfg(feature = "esp32s3")]
type Mask = u32;
/// The blocks of a data block, one bit for each.
#[cfg(not(feature = "esp32s3"))]
type Mask = u64;

const _: () = assert!(MAX_BLOCKS <= Mask::BITS as usize, "blocks are bits of a Mask");

const _: () = assert!(BYTES_MAX == super::ldpc::K_MAX / 8);

/// Code rates times 1024 of the QPSK rows of TS 38.214, table 5.1.3.1-1.
pub(crate) const RATES: [u16; 10] = [120, 157, 193, 251, 308, 379, 449, 526, 602, 679];

/// Block sizes of TS 38.214, table 5.1.3.2-1.
static SIZES: [u16; 93] = [
    24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120, 128, 136, 144, 152, 160, 168, 176, 184, 192, 208, 224, 240,
    256, 272, 288, 304, 320, 336, 352, 368, 384, 408, 432, 456, 480, 504, 528, 552, 576, 608, 640, 672, 704, 736, 768,
    808, 848, 888, 928, 984, 1032, 1064, 1128, 1160, 1192, 1224, 1256, 1288, 1320, 1352, 1416, 1480, 1544, 1608, 1672,
    1736, 1800, 1864, 1928, 2024, 2088, 2152, 2216, 2280, 2408, 2472, 2536, 2600, 2664, 2728, 2792, 2856, 2976, 3104,
    3240, 3368, 3496, 3624, 3752, 3824,
];
