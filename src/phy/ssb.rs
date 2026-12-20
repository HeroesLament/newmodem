//! Layout and known signals of the synchronisation block, TS 38.211
//! section 7.4: 4 symbols by 240 subcarriers.

use super::gold::Gold;
use super::Pci;

/// Subcarriers in the block.
pub const WIDTH: usize = 240;
/// Symbols in the block.
pub const SYMBOLS: usize = 4;
/// Symbol that holds the primary signal.
pub const PSS_SYMBOL: usize = 0;
/// Symbol that holds the secondary signal.
pub const SSS_SYMBOL: usize = 2;
/// Length of the primary and the secondary signal.
pub const SYNC_LEN: usize = 127;
/// Subcarrier of the block on which both signals start.
pub const SYNC_FIRST: usize = 56;
/// Reference subcarriers in the block.
pub const PILOTS: usize = 144;
/// Symbols of the half frame at which the blocks of a cell up to 3 GHz
/// start (case A, 15 kHz).
pub const STARTS: [usize; 4] = [2, 8, 16, 22];

/// Primary signal, +1 or -1, for `nid2` of 0 to 2.
pub fn pss(nid2: u16) -> [i8; SYNC_LEN] {
    let x = m_sequence([0, 1, 1, 0, 1, 1, 1], 4);
    core::array::from_fn(|n| 1 - 2 * x[(n + 43 * nid2 as usize) % SYNC_LEN])
}

/// The secondary signals of all cells, ready to be picked by identity.
pub struct Sss {
    x0: [i8; SYNC_LEN],
    x1: [i8; SYNC_LEN],
}

impl Sss {
    /// Memory for them.
    pub(crate) const EMPTY: Self = Self { x0: [0; SYNC_LEN], x1: [0; SYNC_LEN] };

    /// Prepares the sequences.
    pub const fn new() -> Self {
        const fn sign(mut x: [i8; SYNC_LEN]) -> [i8; SYNC_LEN] {
            let mut i = 0;
            while i < SYNC_LEN {
                x[i] = 1 - 2 * x[i];
                i += 1;
            }
            x
        }
        let start = [1, 0, 0, 0, 0, 0, 0];
        Self { x0: sign(m_sequence(start, 4)), x1: sign(m_sequence(start, 1)) }
    }

    /// Secondary signal, +1 or -1, of one cell.
    pub fn sequence(&self, pci: Pci) -> impl Iterator<Item = i8> + '_ {
        let (nid1, nid2) = (pci.get() as usize / 3, pci.get() as usize % 3);
        let (m0, m1) = (15 * (nid1 / 112) + 5 * nid2, nid1 % 112);
        (0..SYNC_LEN).map(move |n| self.x0[(n + m0) % SYNC_LEN] * self.x1[(n + m1) % SYNC_LEN])
    }
}

impl Default for Sss {
    fn default() -> Self {
        Self::new()
    }
}

/// `x(i+7) = x(i+tap) + x(i)`, as zeros and ones.
const fn m_sequence(start: [i8; 7], tap: usize) -> [i8; SYNC_LEN] {
    let mut x = [0; SYNC_LEN];
    let mut i = 0;
    while i < 7 {
        x[i] = start[i];
        i += 1;
    }
    let mut i = 0;
    while i < SYNC_LEN - 7 {
        x[i + 7] = x[i + tap] ^ x[i];
        i += 1;
    }
    x
}

/// What the reference signal of the broadcast channel tells about timing:
/// which of the blocks of a half frame this is, and which half frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    /// Number of the block in its half frame, 0 to 3.
    pub index: u8,
    /// True in the second half of the frame.
    pub second_half: bool,
}

impl Position {
    /// All eight positions.
    pub fn all() -> impl Iterator<Item = Self> {
        (0..8).map(|i| Self { index: i % 4, second_half: i >= 4 })
    }

    /// First symbol of the block, counted from the start of the frame.
    pub fn first_symbol(self) -> usize {
        STARTS[self.index as usize] + if self.second_half { 70 } else { 0 }
    }
}

/// Signs of the two parts of each reference subcarrier: `(re, im)`, +1 or -1.
pub fn pilots(pci: Pci, position: Position) -> impl Iterator<Item = (i8, i8)> {
    let i = position.index as u32 + if position.second_half { 4 } else { 0 } + 1;
    let id = pci.get() as u32;
    let mut c = Gold::new(((i * (id / 4 + 1)) << 11) + (i << 6) + id % 4);
    (0..PILOTS).map(move |_| {
        let re = 1 - 2 * c.next_bit() as i8;
        (re, 1 - 2 * c.next_bit() as i8)
    })
}

/// Subcarriers of the broadcast channel in `symbol`, reference subcarriers
/// included, as two runs.
pub fn broadcast_runs(symbol: usize) -> [core::ops::Range<usize>; 2] {
    match symbol {
        1 | 3 => [0..WIDTH, WIDTH..WIDTH],
        SSS_SYMBOL => [0..48, 192..WIDTH],
        _ => [0..0, 0..0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_signals_tell_cells_apart() {
        for a in 0..3 {
            for b in 0..3 {
                let sum: i32 = pss(a).iter().zip(pss(b)).map(|(&x, y)| x as i32 * y as i32).sum();
                assert!(if a == b { sum == 127 } else { sum.abs() < 32 }, "{a} {b} {sum}");
            }
        }
        let sss = Sss::new();
        let first: Vec<i8> = sss.sequence(Pci::new(1).unwrap()).collect();
        for id in (0..1008).filter_map(Pci::new) {
            let sum: i32 = first.iter().zip(sss.sequence(id)).map(|(&x, y)| x as i32 * y as i32).sum();
            assert_eq!(sum == 127, id.get() == 1, "{id:?}");
        }
    }

    #[test]
    fn the_block_holds_432_data_and_144_reference_subcarriers() {
        let total: usize = (0..SYMBOLS).flat_map(broadcast_runs).map(|r| r.len()).sum();
        assert_eq!(total, 432 + PILOTS);
    }
}
