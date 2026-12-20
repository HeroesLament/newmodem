//! Short answers on the uplink control channel (format 0), TS 38.211 section
//! 6.3.2.3 and TS 38.213 section 9.2, on the resources every phone may use
//! before it has its own.

use super::fft::root;
use super::gold::Gold;
use super::grid::Row;
use super::math::rotate;
use super::uplink::{Modulator, AMPLITUDE};
use super::Pci;
use crate::radio::Sample;

/// The common sets in format 0, TS 38.213, table 9.2.1-1: blocks in from
/// the edge, and the cyclic shifts. All start at symbol 12 and take two.
const SETS: [(usize, &[u8]); 3] = [(0, &[0, 3]), (0, &[0, 4, 8]), (3, &[0, 4, 8])];

/// Where on the channel to say something.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Place {
    /// Resource block in the first and in the second symbol.
    pub blocks: [usize; 2],
    /// First symbol.
    pub start: usize,
    /// Number of symbols, 1 or 2.
    pub symbols: usize,
    /// Cyclic shift of the sequence, 0 to 11.
    pub shift: u8,
    /// Identity that decides the sequence.
    pub id: u16,
}

/// What to say.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report<'a> {
    /// Whether each data block was good, at most two.
    pub answers: &'a [bool],
    /// Ask for permission to send.
    pub request: bool,
}

impl Report<'_> {
    /// Cyclic shift that stands for it (TS 38.213, sections 9.2.4 and 9.2.5).
    fn shift(&self) -> usize {
        match (self.answers, self.request) {
            ([], _) => 0,
            ([good], request) => 6 * *good as usize + 3 * request as usize,
            ([a, b, ..], request) => {
                (match (a, b) {
                    (false, false) => 0,
                    (false, true) => 3,
                    (true, true) => 6,
                    (true, false) => 9,
                }) + request as usize
            }
        }
    }
}

impl Place {
    /// Works out the place from `set`, the set of common resources the cell
    /// uses before the phone has its own, and `number`, 0 to 15, of the
    /// resource in it, on a channel of `channel` blocks. `None` for sets
    /// other than 0 to 2, the ones in format 0, which version 1 does not
    /// know.
    pub fn common(set: u8, number: usize, pci: Pci, hopping_id: Option<u16>, channel: usize) -> Option<Self> {
        let &(edge, shifts) = SETS.get(set as usize)?;
        if number >= 16 || channel < 8 {
            return None;
        }
        // The second half of the resources starts at the other edge.
        let from_edge = edge + number % 8 / shifts.len();
        let (low, high) = (from_edge, channel - 1 - from_edge);
        let blocks = if number < 8 { [low, high] } else { [high, low] };
        let shift = shifts[number % 8 % shifts.len()];
        Some(Self { blocks, start: 12, symbols: 2, shift, id: hopping_id.unwrap_or(pci.get()) })
    }

    /// Writes the symbols with `report` for slot `number` of a frame. Returns
    /// which symbols of the slot they are.
    pub fn write(&self, number: usize, report: Report<'_>, modulator: &mut Modulator<'_>) -> core::ops::Range<usize> {
        let mut hops = Gold::new(self.id as u32);
        hops.skip_bits(8 * (14 * number + self.start));
        for (i, &block) in self.blocks[..self.symbols].iter().enumerate() {
            let shift = self.shift as usize + report.shift() + hops.next_byte() as usize;
            let mut row = Row::ZERO;
            let places = &mut row.0[12 * block..12 * block + 12];
            for (n, (x, base)) in places.iter_mut().zip(BASE[self.id as usize % 30]).enumerate() {
                // In 512ths of a turn: twelfths and eighths.
                let turn = (shift * n % 12 * 512 + 6) / 12;
                *x = rotate(Sample::new(AMPLITUDE, 0), root(turn as i32 + 64 * base as i32));
            }
            modulator.symbol(&row, self.start + i);
        }
        self.start..self.start + self.symbols
    }
}

/// Phases of the base sequences in eighths of a turn, TS 38.211, table
/// 5.2.2.2-2. Transcribed from OCUDU's copy of the table. See THIRD_PARTY.md and
/// LICENSES/OCUDU-BSD-3-Clause-Open-MPI.txt.
#[rustfmt::skip]
static BASE: [[i8; 12]; 30] = [
    [-3, 1, -3, -3, -3, 3, -3, -1, 1, 1, 1, -3],
    [-3, 3, 1, -3, 1, 3, -1, -1, 1, 3, 3, 3],
    [-3, 3, 3, 1, -3, 3, -1, 1, 3, -3, 3, -3],
    [-3, -3, -1, 3, 3, 3, -3, 3, -3, 1, -1, -3],
    [-3, -1, -1, 1, 3, 1, 1, -1, 1, -1, -3, 1],
    [-3, -3, 3, 1, -3, -3, -3, -1, 3, -1, 1, 3],
    [1, -1, 3, -1, -1, -1, -3, -1, 1, 1, 1, -3],
    [-1, -3, 3, -1, -3, -3, -3, -1, 1, -1, 1, -3],
    [-3, -1, 3, 1, -3, -1, -3, 3, 1, 3, 3, 1],
    [-3, -1, -1, -3, -3, -1, -3, 3, 1, 3, -1, -3],
    [-3, 3, -3, 3, 3, -3, -1, -1, 3, 3, 1, -3],
    [-3, -1, -3, -1, -1, -3, 3, 3, -1, -1, 1, -3],
    [-3, -1, 3, -3, -3, -1, -3, 1, -1, -3, 3, 3],
    [-3, 1, -1, -1, 3, 3, -3, -1, -1, -3, -1, -3],
    [1, 3, -3, 1, 3, 3, 3, 1, -1, 1, -1, 3],
    [-3, 1, 3, -1, -1, -3, -3, -1, -1, 3, 1, -3],
    [-1, -1, -1, -1, 1, -3, -1, 3, 3, -1, -3, 1],
    [-1, 1, 1, -1, 1, 3, 3, -1, -1, -3, 1, -3],
    [-3, 1, 3, 3, -1, -1, -3, 3, 3, -3, 3, -3],
    [-3, -3, 3, -3, -1, 3, 3, 3, -1, -3, 1, -3],
    [3, 1, 3, 1, 3, -3, -1, 1, 3, 1, -1, -3],
    [-3, 3, 1, 3, -3, 1, 1, 1, 1, 3, -3, 3],
    [-3, 3, 3, 3, -1, -3, -3, -1, -3, 1, 3, -3],
    [3, -1, -3, 3, -3, -1, 3, 3, 3, -3, -1, -3],
    [-3, -1, 1, -3, 1, 3, 3, 3, -1, -3, 3, 3],
    [-3, 3, 1, -1, 3, 3, -3, 1, -1, 1, -1, 1],
    [-1, 1, 3, -3, 1, -1, 1, -1, -1, -3, 1, -1],
    [-3, -3, 3, 3, 3, -3, -1, 1, -3, 3, 1, -3],
    [1, -1, 3, 1, 1, -1, -1, -1, 1, 3, -3, 1],
    [-3, 3, -3, 3, -3, -3, 3, -1, -1, 1, 3, -3],
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resources_are_those_of_the_standard() {
        let pci = Pci::new(1).unwrap();
        let place = |n| Place::common(1, n, pci, None, 25).map(|a| (a.blocks, a.shift)).unwrap();
        assert_eq!(place(0), ([0, 24], 0));
        assert_eq!(place(2), ([0, 24], 8));
        assert_eq!(place(7), ([2, 22], 4));
        assert_eq!(place(8), ([24, 0], 0));
        assert_eq!(place(15), ([22, 2], 4));
    }

    #[test]
    fn the_other_sets_in_format_0_too() {
        let pci = Pci::new(1).unwrap();
        let place = |set, n| Place::common(set, n, pci, None, 52).map(|a| (a.blocks, a.shift)).unwrap();
        // Two shifts: four blocks from each edge.
        assert_eq!(place(0, 1), ([0, 51], 3));
        assert_eq!(place(0, 7), ([3, 48], 3));
        assert_eq!(place(0, 10), ([50, 1], 0));
        // Three blocks in from the edges.
        assert_eq!(place(2, 0), ([3, 48], 0));
        assert_eq!(place(2, 15), ([46, 5], 4));
        assert_eq!(Place::common(3, 0, pci, None, 52), None);
    }
}
