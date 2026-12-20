//! Broadcast channel: TS 38.212 section 7.1, and the message it carries,
//! TS 38.331 (MIB).

use super::crc::crc24c;
use super::gold::Gold;
use super::math::mul_conj;
use super::polar::Code;
use super::search::Block;
use super::ssb::{self, Position, PILOTS};
use super::Pci;
use crate::radio::Sample;

/// Bits of the message, with the timing bits the physical layer adds.
pub(crate) const PAYLOAD: usize = 32;
const CHECKSUM: usize = 24;
/// Bits sent in each block.
pub(crate) const SENT: usize = 864;

/// Where bit `j` of the payload goes before scrambling (table 7.1.1-1).
pub(crate) const ORDER: [u8; PAYLOAD] = [
    16, 23, 18, 17, 8, 30, 10, 6, 24, 7, 0, 5, 3, 2, 1, 4, 9, 11, 12, 13, 14, 15, 19, 20, 21, 22,
    25, 26, 27, 28, 29, 31,
];

/// What a cell broadcasts in its synchronisation block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Broadcast {
    /// Number of the frame, 0 to 1023.
    pub frame: u16,
    /// The message itself.
    pub mib: Mib,
}

/// Master information block, without the frame number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mib {
    /// Spacing of the first control channel and of SIB1.
    pub common_spacing: Spacing,
    /// Subcarriers between the block and the grid of resource blocks, 0 to 31.
    pub ssb_subcarrier_offset: u8,
    /// First reference symbol of the data channels.
    pub dmrs_position: DmrsPosition,
    /// Where to look for the control channel of SIB1: table rows of CORESET 0
    /// in the high four bits, of search space 0 in the low four.
    pub sib1_config: u8,
    /// True if phones must stay off this cell.
    pub barred: bool,
    /// True if a barred phone may use other cells on this frequency.
    pub reselection_allowed: bool,
}

/// Subcarrier spacing below 6 GHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spacing {
    /// 15 kHz.
    Khz15,
    /// 30 kHz.
    Khz30,
}

/// First reference symbol of a slot, counted from 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DmrsPosition {
    /// The third symbol.
    Symbol2,
    /// The fourth symbol.
    Symbol3,
}

/// Decodes the block of cell `pci`. `None` if the checksum does not match.
#[inline(never)]
pub(crate) fn decode(block: &Block, pci: Pci) -> Option<(Broadcast, Position)> {
    let position = Position::all().max_by_key(|&p| pilot_fit(block, pci, p))?;
    let soft = soft_bits(block, pci, position);
    let mut bits = [0u8; PAYLOAD + CHECKSUM];
    Code::new(bits.len(), SENT)?.decode(&soft, &mut bits);
    if crc24c(bits) != 0 {
        return None;
    }
    let payload = bits.first_chunk()?;
    let (broadcast, second_half) = unpack(payload, pci);
    (second_half == position.second_half).then_some((broadcast, position))
}

/// Subcarriers `(symbol, k)` of the broadcast channel, in order. Every fourth
/// one, starting from `pci mod 4`, is a reference.
pub(crate) fn subcarriers() -> impl Iterator<Item = (usize, usize)> {
    (0..ssb::SYMBOLS).flat_map(|l| ssb::broadcast_runs(l).into_iter().flatten().map(move |k| (l, k)))
}

pub(crate) fn is_pilot(k: usize, pci: Pci) -> bool {
    k % 4 == pci.get() as usize % 4
}

/// The channel as seen by each reference subcarrier: `(symbol, k, value)`.
fn channel(block: &Block, pci: Pci, position: Position) -> impl Iterator<Item = (usize, usize, Sample)> + '_ {
    let places = subcarriers().filter(move |&(_, k)| is_pilot(k, pci));
    places.zip(ssb::pilots(pci, position)).map(|((l, k), (re, im))| {
        let y = block.symbols[l][k];
        let (yr, yi, pr, pi) = (y.re as i32, y.im as i32, re as i32, im as i32);
        let half = |v: i32| (v >> 1) as i16;
        (l, k, Sample::new(half(yr * pr + yi * pi), half(yi * pr - yr * pi)))
    })
}

/// How well the reference signal of `position` fits. Compares neighbours, so
/// that neither the channel nor the timing has to be known.
fn pilot_fit(block: &Block, pci: Pci, position: Position) -> u64 {
    let (mut re, mut im) = (0i64, 0i64);
    let mut last: Option<(usize, usize, Sample)> = None;
    for here in channel(block, pci, position) {
        if let Some(before) = last.filter(|b| b.0 == here.0 && b.1 + 4 == here.1) {
            let p = mul_conj(here.2, before.2);
            re += (p.re >> 8) as i64;
            im += (p.im >> 8) as i64;
        }
        last = Some(here);
    }
    (re * re + im * im) as u64
}

/// Removes the channel and the scrambling. Positive means 0.
fn soft_bits(block: &Block, pci: Pci, position: Position) -> [i8; SENT] {
    let mut pilots = [(0, 0, Sample::ZERO); PILOTS];
    for (slot, p) in pilots.iter_mut().zip(channel(block, pci, position)) {
        *slot = p;
    }
    // Bring the symbols back to one scale: every halving counts twice, once
    // in the signal and once in the channel.
    let least = block.halvings.iter().min().copied().unwrap_or(0);
    let mut values = [0i64; SENT];
    let mut next = 0;
    let data = subcarriers().filter(|&(_, k)| !is_pilot(k, pci));
    for ((l, k), pair) in data.zip(values.chunks_exact_mut(2)) {
        // `next` is the first reference above this subcarrier.
        while next < PILOTS && (pilots[next].0, pilots[next].1) < (l, k) {
            next += 1;
        }
        let near = |i: Option<usize>| {
            i.and_then(|i| pilots.get(i)).filter(|p| p.0 == l && p.1.abs_diff(k) < 4)
        };
        let h = match (near(next.checked_sub(1)), near(Some(next))) {
            (Some(a), Some(b)) => {
                let (wa, wb) = ((b.1 - k) as i32, (k - a.1) as i32);
                let mix = |a: i16, b: i16| ((a as i32 * wa + b as i32 * wb) >> 2) as i16;
                Sample::new(mix(a.2.re, b.2.re), mix(a.2.im, b.2.im))
            }
            (Some(p), None) | (None, Some(p)) => p.2,
            (None, None) => Sample::ZERO,
        };
        let z = mul_conj(block.symbols[l][k], h);
        let back = 2 * (block.halvings[l] - least);
        pair[0] = (z.re as i64) << back;
        pair[1] = (z.im as i64) << back;
    }

    let mean = values.iter().map(|v| v.unsigned_abs()).sum::<u64>() / SENT as u64;
    let mut scrambling = Gold::new(pci.get() as u32);
    scrambling.skip_bits(position.index as usize * SENT);
    values.map(|v| {
        let v = if scrambling.next_bit() == 1 { -v } else { v };
        // The mean lands on 32.
        (v * 32 / (mean as i64 + 1)).clamp(-127, 127) as i8
    })
}

/// Sequence that hides the payload. The frame and half frame bits stay
/// readable, because they choose the sequence.
pub(crate) fn scramble(bits: &mut [u8; PAYLOAD], pci: Pci) {
    let open = [ORDER[7], ORDER[8], ORDER[10]].map(usize::from);
    let version = 2 * bits[open[0]] + bits[open[1]];
    let mut c = Gold::new(pci.get() as u32);
    c.skip_bits((PAYLOAD - open.len()) * version as usize);
    for (i, bit) in bits.iter_mut().enumerate() {
        if !open.contains(&i) {
            *bit ^= c.next_bit();
        }
    }
}

/// Reads the decoded payload. Returns the message and the half frame bit.
fn unpack(scrambled: &[u8; PAYLOAD], pci: Pci) -> (Broadcast, bool) {
    let mut bits = *scrambled;
    scramble(&mut bits, pci);
    // The frame number comes first, then the half frame and the last bit of
    // the subcarrier offset, then the rest.
    let at = |j: usize| bits[ORDER[j] as usize];
    let number = |range: core::ops::Range<usize>| range.fold(0u16, |n, j| n << 1 | at(j) as u16);
    // Bits 14.. are the message without its frame number, bit 0 of which
    // only tells that this is a MIB.
    let mib = Mib {
        common_spacing: if at(15) == 0 { Spacing::Khz15 } else { Spacing::Khz30 },
        ssb_subcarrier_offset: (at(11) << 4) | number(16..20) as u8,
        dmrs_position: if at(20) == 0 { DmrsPosition::Symbol2 } else { DmrsPosition::Symbol3 },
        sib1_config: number(21..29) as u8,
        barred: at(29) == 0,
        reselection_allowed: at(30) == 0,
    };
    (Broadcast { frame: number(0..10), mib }, at(10) == 1)
}
