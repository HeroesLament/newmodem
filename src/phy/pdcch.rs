//! Control channel: TS 38.211 section 7.3.2, TS 38.212 section 7.3 and
//! TS 38.213 sections 10 and 13.

use super::crc::crc24c;
use super::gold::Gold;
use super::grid::{descramble, signs, soft_shift, start_and_length, Row, Slot};
use super::kernel::{self, Bytes};
use super::pbch::{DmrsPosition, Spacing};
use super::polar::Code;
use super::search::Cell;
use super::waveform::Waveform;
use super::{parts, vectors, vectors_mut, Pci, MAX_BLOCKS};
use crate::radio::Sample;

/// Identity a message on the control channel is addressed to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rnti(pub u16);

impl Rnti {
    /// System information, for everyone.
    pub const SYSTEM: Self = Self(0xffff);
}

/// Resource blocks of the first control region.
pub const REGION_BLOCKS: usize = 24;

/// Most resource blocks of any control region: whole groups of six that fit
/// the widest channel.
pub const MAX_REGION_BLOCKS: usize = MAX_BLOCKS / 6 * 6;

/// Bits that number the blocks of a channel of `blocks` (TS 38.214, section
/// 5.1.2.2.2).
pub const fn block_bits(blocks: usize) -> usize {
    let values = blocks * (blocks + 1) / 2;
    (usize::BITS - (values - 1).leading_zeros()) as usize
}

/// The first control region (CORESET 0), where everyone looks for SIB1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    /// First subcarrier in the grid.
    first: usize,
    symbols: usize,
    pci: Pci,
    /// Slot of an even frame from which SIB1 may be announced.
    slot: usize,
    /// Blocks of the data channel that goes with it, from `first`.
    pub(crate) channel: usize,
    /// Resource blocks of the region itself, a multiple of six.
    blocks: usize,
    /// True if its elements are dealt out over all of it, and messages may be
    /// of any size. If not, all have four elements.
    dealt: bool,
    /// First reference symbol of the data channel.
    pub(crate) dmrs_position: DmrsPosition,
    /// First subcarrier of the cell's synchronisation block in the grid.
    ssb: usize,
    /// The signal the grid is made from.
    pub(crate) wave: Waveform,
}

impl Region {
    /// Reads the place of the region from the broadcast of `cell`, whose
    /// synchronisation block lies `ssb_offset` subcarriers from the centre.
    /// `None` for the layouts that version 1 does not know: they do not fit a
    /// 5 MHz channel or need two looks in one slot.
    pub fn new(cell: &Cell, ssb_offset: i16) -> Option<Self> {
        Self::in_wave(cell, ssb_offset, Waveform::NARROW)
    }

    /// [`new`](Self::new) for a grid made from `wave`.
    pub fn in_wave(cell: &Cell, ssb_offset: i16, wave: Waveform) -> Option<Self> {
        let mib = &cell.broadcast.mib;
        let width = wave.width();
        if mib.common_spacing != Spacing::Khz15 || mib.ssb_subcarrier_offset >= 24 {
            return None;
        }
        // TS 38.213, tables 13-1 and 13-11.
        let (symbols, below) = match mib.sib1_config >> 4 {
            row @ 0..=2 => (2, 2 * row),
            row @ 3..=5 => (3, 2 * (row - 3)),
            _ => return None,
        };
        let slot = match mib.sib1_config & 15 {
            0 => 0,
            2 => 2,
            4 => 5,
            6 => 7,
            _ => return None,
        };
        let block = width as i32 / 2 + ssb_offset as i32 - super::ssb::WIDTH as i32 / 2;
        let first = block - mib.ssb_subcarrier_offset as i32 - 12 * below as i32;
        let first = usize::try_from(first).ok()?;
        let ssb = usize::try_from(block).ok().filter(|b| b + super::ssb::WIDTH <= width)?;
        (first % 12 == 0 && first + 12 * REGION_BLOCKS <= width).then_some(Self {
            ssb,
            first,
            symbols,
            pci: cell.pci,
            slot: slot + cell.ssb_index as usize,
            channel: REGION_BLOCKS,
            blocks: REGION_BLOCKS,
            dealt: true,
            dmrs_position: mib.dmrs_position,
            wave,
        })
    }

    /// Elements of the region.
    pub fn elements(&self) -> usize {
        self.blocks * self.symbols / 6
    }

    #[cfg(test)]
    pub(crate) fn for_tests(pci: Pci) -> Self {
        Self {
            first: 12,
            symbols: 2,
            pci,
            slot: 0,
            channel: REGION_BLOCKS,
            blocks: REGION_BLOCKS,
            dealt: true,
            dmrs_position: DmrsPosition::Symbol2,
            ssb: 30,
            wave: Waveform::NARROW,
        }
    }

    /// The same region in a grid made from `wave`, with the cell's block
    /// moved to stay in the middle.
    #[cfg(test)]
    pub(crate) fn in_wave_for_tests(self, wave: Waveform) -> Self {
        let moved = (wave.width() - self.wave.width()) / 2;
        Self { wave, first: self.first + moved, ssb: self.ssb + moved, ..self }
    }

    /// The region of one phone that has settings of its own: the lowest 24
    /// blocks in two symbols, with two places for small messages or one for a
    /// large one, and the whole
    /// channel for data.
    pub fn own(&self) -> Self {
        self.own_of(REGION_BLOCKS)
    }

    /// [`own`](Self::own), for a region of `blocks` from the edge of the
    /// channel. Fewer than asked if they do not fit.
    pub fn own_of(&self, blocks: usize) -> Self {
        let blocks = blocks.min(self.wave.blocks().min(MAX_REGION_BLOCKS) / 6 * 6);
        Self { first: 0, symbols: 2, slot: 0, channel: self.wave.blocks(), blocks, dealt: false, ..*self }
    }

    /// Length of the messages to look for in the region: those about the
    /// downlink (format 1_0) and the uplink (format 0_0) are made as long as
    /// each other, in the common region as long as the first (TS 38.212,
    /// section 7.3.1.0).
    pub fn message_bits(&self) -> usize {
        let down = 28 + block_bits(self.channel);
        let up = 20 + block_bits(self.wave.blocks());
        if self.dealt {
            down
        } else {
            down.max(up)
        }
    }

    /// Bits that number the blocks of the downlink and of the uplink in its
    /// messages.
    pub(crate) fn block_fields(&self) -> (usize, usize) {
        (block_bits(self.channel), block_bits(self.wave.blocks()))
    }

    /// First subcarrier of the region in the grid.
    pub(crate) fn first(&self) -> usize {
        self.first
    }

    /// Identity of the cell.
    pub(crate) fn pci(&self) -> Pci {
        self.pci
    }

    /// First subcarrier of the synchronisation block in the grid.
    pub fn ssb(&self) -> usize {
        self.ssb
    }

    /// Symbols the region takes at the start of a slot.
    pub fn symbols(&self) -> usize {
        self.symbols
    }

    /// Slots of an even frame in which SIB1 may be announced.
    pub fn slots(&self) -> [usize; 2] {
        [self.slot, self.slot + 1]
    }

    /// Looks for a message of `bits.len()` bits to `rnti` in all places it
    /// may be. Puts the first one found into `bits` and returns the number of
    /// its first control channel element.
    ///
    /// # Panics
    /// If `bits` holds more than [`MESSAGE_MAX`].
    pub fn find(&self, slot: &Slot, number: usize, rnti: Rnti, bits: &mut [u8]) -> Option<usize> {
        self.each(slot, number, rnti, bits, |_, _| true)
    }

    /// Looks for all messages as [`find`](Self::find) does, and hands each to
    /// `take`, until that returns true.
    ///
    /// # Panics
    /// If `bits` holds more than [`MESSAGE_MAX`].
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn each(
        &self,
        slot: &Slot,
        number: usize,
        rnti: Rnti,
        bits: &mut [u8],
        mut take: impl FnMut(&[u8], usize) -> bool,
    ) -> Option<usize> {
        let pilots: [Pilots; 3] = core::array::from_fn(|l| {
            if l < self.symbols {
                Pilots::new(slot.row(l), self.first, self.blocks, signs(number, l, self.pci.get() as u32, 0))
            } else {
                Pilots([Sample::ZERO; PILOTS + 4])
            }
        });
        // In most slots nobody is called, which shows at a glance.
        if !pilots.iter().any(Pilots::anything) {
            return None;
        }
        let sums = self.sums(&pilots);
        // Elements of six blocks by one symbol, of which the region holds
        // this many.
        let elements = self.elements();
        // The size that the cell is most likely to use comes first. The
        // elements of a message that was found hold no other, which saves
        // decoding its halves, or what it is half of, in vain.
        // In its own region, where the places depend on the phone's
        // address and the slot, all of them are tried.
        let sizes = if self.dealt { &[(4, 4), (8, 2), (16, 1)][..] } else { &[(8, 0), (4, 0)] };
        let mut taken = 0u64;
        for &(size, tries) in sizes.iter().filter(|s| s.0 <= elements) {
            let tries = if tries == 0 { elements / size } else { tries };
            let mut last = None;
            for m in 0..tries {
                let first = size * (m * elements / (size * tries) % (elements / size));
                let these = ((1u64 << size) - 1) << first;
                // Small regions offer the same place more than once.
                if last.replace(first) == Some(first) || taken & these != 0 {
                    continue;
                }
                let groups = self.groups(first..first + size);
                // Most places are empty most of the time, and finding that out
                // takes much less time than decoding.
                let Some(power) = self.power(&sums, groups) else { continue };
                if self.read(slot, &pilots, groups, size, power, rnti, bits) {
                    taken |= these;
                    if take(bits, first) {
                        return Some(first);
                    }
                }
            }
        }
        None
    }

    /// Blocks by which the region is dealt out at once.
    fn group_blocks(&self) -> usize {
        6 / self.symbols
    }

    /// The groups of blocks that hold `elements`, one bit for each.
    fn groups(&self, elements: core::ops::Range<usize>) -> u32 {
        // Elements are dealt out in two rows, then shifted by the identity of
        // the cell.
        let groups = self.blocks / self.group_blocks();
        if !self.dealt {
            return elements.fold(0, |all, x| all | 1 << x);
        }
        let place = |x: usize| (x % 2 * (groups / 2) + x / 2 + self.pci.get() as usize) % groups;
        elements.fold(0, |all, x| all | 1 << place(x))
    }

    fn blocks(&self, groups: u32) -> impl Iterator<Item = usize> + Clone {
        let size = self.group_blocks();
        (0..self.blocks).filter(move |b| groups >> (b / size) & 1 == 1)
    }

    /// For each block: the products of neighbouring reference subcarriers
    /// added up, and their power, with the scale to undo.
    fn sums(&self, pilots: &[Pilots; 3]) -> ([[i32; 3]; MAX_REGION_BLOCKS], u32) {
        // All sums have to fit 32 bits: 9 products of 11 bits and a sign each,
        // for 24 blocks.
        let all = pilots.iter().flat_map(|p| &p.0);
        let size = all.fold(0, |m, p| m | (p.re ^ p.re >> 15) | (p.im ^ p.im >> 15));
        let shift = (16 - (size as u16).leading_zeros()).saturating_sub(11);
        let mut sums = [[0; 3]; MAX_REGION_BLOCKS];
        for pilots in &pilots[..self.symbols] {
            for (sum, p) in sums.iter_mut().zip(pilots.0.chunks_exact(3)) {
                let [a, b, c] = [0, 1, 2].map(|i| ((p[i].re >> shift) as i32, (p[i].im >> shift) as i32));
                sum[0] += a.0 * b.0 + a.1 * b.1 + b.0 * c.0 + b.1 * c.1;
                sum[1] += b.1 * a.0 - b.0 * a.1 + c.1 * b.0 - c.0 * b.1;
                sum[2] += a.0 * a.0 + a.1 * a.1 + b.0 * b.0 + b.1 * b.1 + c.0 * c.0 + c.1 * c.1;
            }
        }
        (sums, 2 * shift)
    }

    /// Mean power of the channel in `groups`, or `None` if nothing like a
    /// reference signal is there. Neighbours see about the same channel, so
    /// that their products add up only if what was sent is as expected.
    fn power(&self, (sums, scale): &([[i32; 3]; MAX_REGION_BLOCKS], u32), groups: u32) -> Option<u32> {
        let (mut sum, mut count) = ([0i64; 3], 0);
        for block in self.blocks(groups) {
            sum.iter_mut().zip(&sums[block]).for_each(|(sum, &v)| *sum += v as i64);
            count += 3 * self.symbols as i64;
        }
        let [re, im, power] = sum;
        // Two products for three powers: a clean signal gives 2/3, and noise
        // next to nothing. A third is half way.
        let there = power > 0 && 9 * (re * re + im * im) > power * power;
        there.then(|| ((sum[2] / count) as u32) << scale)
    }

    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    fn read(
        &self,
        slot: &Slot,
        pilots: &[Pilots; 3],
        groups: u32,
        size: usize,
        power: u32,
        rnti: Rnti,
        bits: &mut [u8],
    ) -> bool {
        let mut soft = [Bytes::ZERO; 16 * 108 / 16];
        let sent = size * 108;
        let flat = kernel::flat_mut(&mut soft);
        let mut to = flat.chunks_exact_mut(18);
        let halvings = |l: usize| slot.row(l).halvings as i32;
        for (l, pilots) in pilots[..self.symbols].iter().enumerate() {
            let row = slot.row(l);
            let channel = pilots.channel(self.group_blocks());
            let mut all = [Bytes::ZERO; 12 * MAX_REGION_BLOCKS / 8];
            let from = self.first / 4;
            let shift = soft_shift(power) as i32 - 2 * (halvings(l) - halvings(0));
            kernel::demap(&row.lanes()[from..], channel.lanes(), shift.max(0) as u32, &mut all);
            let all = kernel::flat(&all);
            for (block, to) in self.blocks(groups).zip(&mut to) {
                // All but the reference subcarriers 1, 5 and 9, two bits each.
                let from = &all[24 * block..24 * block + 24];
                to[..2].copy_from_slice(&from[..2]);
                to[2..8].copy_from_slice(&from[4..10]);
                to[8..14].copy_from_slice(&from[12..18]);
                to[14..].copy_from_slice(&from[20..]);
            }
        }
        descramble(&mut soft, sent, &mut Gold::new(self.pci.get() as u32));

        let mut coded = [0u8; MESSAGE_MAX + 24];
        let coded = &mut coded[..bits.len() + 24];
        let Some(code) = Code::new(coded.len(), sent) else { return false };
        code.decode(&kernel::flat(&soft)[..sent], coded);
        // The checksum counts 24 ones in front, and its end hides the address.
        for (i, bit) in coded.iter_mut().rev().take(16).enumerate() {
            *bit ^= (rnti.0 >> i & 1) as u8;
        }
        let found = crc24c(core::iter::repeat_n(1, 24).chain(coded.iter().copied())) == 0;
        if found {
            bits.copy_from_slice(&coded[..bits.len()]);
        }
        found
    }
}

/// Reference subcarriers of the region in one symbol.
const PILOTS: usize = 3 * MAX_REGION_BLOCKS;

/// The channel at the reference subcarriers of one symbol: 1, 5 and 9 of each
/// block. Four more at the end are silent.
#[repr(align(16))]
struct Pilots([Sample; PILOTS + 4]);

impl Pilots {
    /// Those of a region of `blocks` starting at subcarrier `first`; silent
    /// beyond it.
    fn new(row: &Row, first: usize, blocks: usize, signs: [u8; PILOTS / 4]) -> Self {
        let mut pilots = Self([Sample::ZERO; PILOTS + 4]);
        let places = row.0[first..first + 12 * blocks].chunks_exact(4);
        pilots.0.iter_mut().zip(places).for_each(|(p, y)| *p = y[1]);
        kernel::unsign(vectors_mut(&mut pilots.0), &signs);
        pilots
    }

    /// False if nothing in the symbol looks like the reference signal: see
    /// [`Region::power`], here for all places at once. One small message fills
    /// at least a third of the region. Anything else gives a sum around
    /// nothing, with a spread of an eighth of the power.
    fn anything(&self) -> bool {
        let this = &self.0[..PILOTS];
        let power = kernel::correlate(parts(&self.0), vectors(this), 8);
        // All but the last compared with the one after it.
        let alike = kernel::correlate(parts(&self.0[1..]), vectors(&this[..PILOTS - 4]), 8);
        power > 0 && alike > power / 5
    }

    /// The channel at all subcarriers of the region: straight lines between
    /// the references of each group of blocks, as other groups may be empty.
    fn channel(&self, group_blocks: usize) -> Row {
        let mut row = Row::ZERO;
        for (pilots, out) in
            self.0[..PILOTS].chunks_exact(3 * group_blocks).zip(row.0.chunks_exact_mut(12 * group_blocks))
        {
            let (Some(&first), Some(&last)) = (pilots.first(), pilots.last()) else { continue };
            out[0] = first;
            let (lines, end) = out[1..].split_at_mut(4 * (pilots.len() - 1));
            end.fill(last);
            for (pair, out) in pilots.windows(2).zip(lines.chunks_exact_mut(4)) {
                let (a, b) = (pair[0], pair[1]);
                let (dr, di) = (b.re as i32 - a.re as i32, b.im as i32 - a.im as i32);
                for (i, out) in out.iter_mut().enumerate() {
                    let i = i as i32;
                    *out = Sample::new((a.re as i32 + ((dr * i) >> 2)) as i16, (a.im as i32 + ((di * i) >> 2)) as i16);
                }
            }
        }
        row
    }
}

/// Most bits in a message, without its checksum.
pub const MESSAGE_MAX: usize = 100;

/// Where a data block is, as announced to everyone (DCI format 1_0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Announcement {
    /// First resource block, counted in the region.
    pub first_block: usize,
    /// Number of resource blocks.
    pub blocks: usize,
    /// Row of the table of times.
    pub time: u8,
    /// True if the blocks are spread over the region.
    pub spread: bool,
    /// Row of the table of rates.
    pub rate: u8,
    /// Redundancy version.
    pub version: u8,
}

impl Announcement {
    /// Room for the longest message of any region: those about the
    /// downlink in the widest channel. Those of a region are
    /// [`Region::message_bits`] long.
    pub const BITS: usize = 28 + block_bits(MAX_BLOCKS);

    /// Reads the message about a channel of `size` blocks. `None` if its blocks
    /// do not fit.
    pub fn parse(bits: &[u8; Self::BITS], size: usize) -> Option<Self> {
        let number = |from: usize, n: usize| bits[from..from + n].iter().fold(0usize, |v, &b| v << 1 | b as usize);
        let f = block_bits(size);
        let (first_block, blocks) = start_and_length(number(0, f), size)?;
        Some(Self {
            first_block,
            blocks,
            time: number(f, 4) as u8,
            spread: bits[f + 4] == 1,
            rate: number(f + 5, 5) as u8,
            version: number(f + 10, 2) as u8,
        })
    }
}

/// A data block for one phone, and how to answer it (DCI format 1_0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Assignment {
    /// Where the block is.
    pub place: Announcement,
    /// Changes when the block is a new one, and stays when it is sent again.
    pub new_data: bool,
    /// Which of 16 blocks in flight it is.
    pub process: u8,
    /// Number of the resource for the answer, among the 16 that every phone
    /// of the cell knows before it has a connection.
    pub resource: usize,
    /// What the message itself says of the resource, 0 to 7: the number of
    /// the resource among those the connection gave this phone.
    pub indicator: usize,
    /// Slots from the block to the answer.
    pub delay: usize,
}

impl Assignment {
    /// Reads the message. `None` if it is of another kind, or its blocks do
    /// not fit the region. `element` is the one it started at.
    pub fn parse(bits: &[u8; Announcement::BITS], element: usize, region: &Region) -> Option<Self> {
        if bits[0] != 1 {
            return None;
        }
        // But for the first bit and one for new data, it starts like an
        // announcement.
        let f = region.block_fields().0;
        let mut place = [0; Announcement::BITS];
        place[..f + 10].copy_from_slice(&bits[1..f + 11]);
        place[f + 10..f + 12].copy_from_slice(&bits[f + 12..f + 14]);
        let number = |from: usize, n: usize| bits[from..from + n].iter().fold(0usize, |v, &b| v << 1 | b as usize);
        Some(Self {
            place: Announcement::parse(&place, region.channel)?,
            new_data: bits[f + 11] == 1,
            process: number(f + 14, 4) as u8,
            // TS 38.213, section 9.2.1.
            resource: 2 * element / region.elements() + 2 * number(f + 22, 3),
            indicator: number(f + 22, 3),
            delay: number(f + 25, 3) + 1,
        })
    }
}

/// Permission for one phone to send a data block (DCI format 0_0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Permission {
    /// Resource blocks, as one number.
    pub blocks: usize,
    /// Row of the table of times.
    pub time: usize,
    /// Row of the table of rates.
    pub rate: u8,
    /// Changes for a new block, and stays when the last is wanted again.
    pub new_data: bool,
    /// Redundancy version.
    pub version: u8,
    /// Which of 16 blocks in flight it is.
    pub process: u8,
    /// How the power is to change, in decibels (TS 38.213, table 7.1.1-1).
    pub power: i8,
}

impl Permission {
    /// Reads the message found in `region`. `None` if it is of another
    /// kind, or lets the block hop.
    pub fn parse(bits: &[u8; Announcement::BITS], region: &Region) -> Option<Self> {
        let number = |from: usize, n: usize| bits[from..from + n].iter().fold(0usize, |v, &b| v << 1 | b as usize);
        let f = region.block_fields().1;
        (bits[0] == 0 && bits[f + 5] == 0).then(|| Self {
            blocks: number(1, f),
            time: number(f + 1, 4),
            rate: number(f + 6, 5) as u8,
            new_data: bits[f + 11] == 1,
            version: number(f + 12, 2) as u8,
            process: number(f + 14, 4) as u8,
            power: [-1, 0, 1, 3][number(f + 18, 2)],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_and_length_survive_the_round_trip() {
        for blocks in 1..=24 {
            for first_block in 0..=24 - blocks {
                let value = if blocks - 1 <= 12 {
                    24 * (blocks - 1) + first_block
                } else {
                    24 * (24 - blocks + 1) + 23 - first_block
                };
                let mut bits = [0; Announcement::BITS];
                for (i, bit) in bits[..9].iter_mut().enumerate() {
                    *bit = (value >> (8 - i) & 1) as u8;
                }
                let a = Announcement::parse(&bits, REGION_BLOCKS).unwrap();
                assert_eq!((a.first_block, a.blocks), (first_block, blocks));
            }
        }
    }

    #[test]
    fn messages_are_as_long_as_the_standard_says() {
        assert_eq!([24, 25, 51, 52, 106, 273].map(block_bits), [9, 9, 11, 11, 13, 16]);
        let pci = Pci::new(1).unwrap();
        // The common region: as long as the message about the downlink, with
        // the uplink message filled up to it.
        assert_eq!(Region::for_tests(pci).message_bits(), 37);
        let wide = Region::for_tests(pci)
            .in_wave_for_tests(Waveform::new(super::super::waveform::Spacing::Khz15, 52).unwrap());
        assert_eq!(wide.message_bits(), 37);
        // The phone's own: the downlink of 52 blocks takes 11 bits.
        assert_eq!(wide.own_of(48).message_bits(), 39);
        assert_eq!(wide.own_of(48).elements(), 16);
        assert_eq!(Region::for_tests(pci).own().message_bits(), 37);
    }
}
