//! From a recorded slot to subcarriers, and from those to soft bits.

use super::fft::{self, Symbol};
use super::gold::Gold;
use super::kernel::{self, Bytes, Lanes};
use super::waveform::{Waveform, MAX_SLOT, MAX_WIDTH};
use crate::radio::Sample;

/// Symbols in a slot.
pub use super::waveform::SYMBOLS;

/// How the radio is tuned, and by how much it misses the cell.
///
/// The miss has to be small against the subcarrier spacing, a few hundred
/// hertz at most: only its effect from symbol to symbol is made up for, not
/// the one inside a symbol. A radio further off has to be tuned again.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    /// Centre of the channel, in hertz.
    pub centre_hz: u32,
    /// How much higher the cell is, in hertz.
    pub offset_hz: i32,
    /// The signal the radio samples: rate, transform and channel.
    pub wave: Waveform,
}

impl Tuning {
    /// The radio at `centre_hz`, with the cell `offset_hz` higher, in the
    /// narrow waveform.
    pub const fn new(centre_hz: u32, offset_hz: i32) -> Self {
        Self { centre_hz, offset_hz, wave: Waveform::NARROW }
    }

    /// By how much symbol `l` of a slot has to be turned to take the radio out
    /// of it, in 512ths of a turn.
    pub(crate) fn phase(&self, l: usize) -> i32 {
        let wave = self.wave.fixed();
        let rate = wave.sample_rate_hz() as u64;
        let body = symbol_start(wave, l) as u64;
        // The carrier starts every symbol with the same phase, the radio's
        // oscillator runs on (TS 38.211, section 5.4).
        let turned = self.centre_hz as u64 % rate * body % rate;
        let back = (turned * 512 / rate) as i32;
        // The drift up to the middle of the symbol.
        let middle = body as i64 + wave.fft() as i64 / 2;
        let drift = (self.offset_hz as i64 * middle * 512 / rate as i64) as i32;
        back - drift
    }
}

/// Symbols of a slot that belong to a data block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// The first one.
    pub start: usize,
    /// How many.
    pub symbols: usize,
}

impl Span {
    /// Reads both from their one `number` (TS 38.214, section 5.1.2.1).
    pub fn new(number: usize) -> Option<Self> {
        let (start, symbols) = start_and_length(number, SYMBOLS)?;
        Some(Self { start, symbols })
    }
}

/// Start and length of a run of things among `size`, which share one `number`
/// (TS 38.214, sections 5.1.2.1 and 5.1.2.2.2).
pub(crate) fn start_and_length(number: usize, size: usize) -> Option<(usize, usize)> {
    let (mut start, mut length) = (number % size, number / size + 1);
    if start + length > size {
        (start, length) = (size - 1 - start, (size + 2).checked_sub(length)?);
    }
    (length > 0 && start + length <= size).then_some((start, length))
}

/// Subcarriers of one symbol, aligned for vector units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Row(pub [Sample; MAX_WIDTH]);

/// Subcarriers of one symbol, as received.
#[derive(Clone, Copy, Debug)]
pub struct Received {
    row: Row,
    /// Times the symbol was halved on the way.
    pub(crate) halvings: u32,
}

impl core::ops::Deref for Received {
    type Target = Row;
    fn deref(&self) -> &Row {
        &self.row
    }
}

impl Row {
    /// A silent row.
    pub const ZERO: Self = Self([Sample::ZERO; MAX_WIDTH]);

    pub(crate) fn vectors_mut(&mut self) -> &mut [Lanes] {
        super::vectors_mut(&mut self.0)
    }

    /// The row as vectors of four subcarriers.
    #[allow(unsafe_code)]
    pub(crate) fn lanes(&self) -> &[Lanes; MAX_WIDTH / 4] {
        // SAFETY: both are `2 * MAX_WIDTH` `i16` in a row, aligned to 16 bytes.
        unsafe { &*core::ptr::from_ref(self).cast() }
    }
}

/// Samples a recording of a slot has to hold: the vector units read a little
/// past the end.
pub const RECORDING: usize = MAX_SLOT + 8;

/// One slot as subcarriers (21 KB).
pub struct Slot {
    rows: [Received; SYMBOLS],
    scratch: [Symbol; 2],
}

impl Slot {
    /// A silent slot.
    pub const ZERO: Self =
        Self { rows: [Received { row: Row::ZERO, halvings: 0 }; SYMBOLS], scratch: [Symbol::ZERO; 2] };

    /// Turns the symbols in `range` of a recording into subcarriers. The
    /// recording starts [`EARLY`](super::EARLY) samples before the slot.
    ///
    /// # Panics
    /// If `range` goes past the slot.
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn load(&mut self, recording: &[Sample; RECORDING], range: core::ops::Range<usize>, tuning: Tuning) {
        let [x, scratch] = &mut self.scratch;
        let wave = tuning.wave.fixed();
        for l in range {
            let at = symbol_start(wave, l);
            let halvings = fft::channel(&recording[at..], wave, tuning.phase(l), scratch, x);
            let received = &mut self.rows[l];
            received.halvings = halvings;
            kernel::copy(x.vectors(), received.row.vectors_mut());
        }
    }

    /// Subcarriers of one symbol.
    pub fn row(&self, l: usize) -> &Received {
        &self.rows[l]
    }
}

/// Samples from the start of a slot to the body of one of its symbols.
pub(crate) const fn symbol_start(wave: Waveform, l: usize) -> usize {
    let wave = wave.fixed();
    wave.symbol_start(l) + wave.cp(l)
}

const _: () = assert!(symbol_start(Waveform::NARROW, SYMBOLS - 1) + 512 == 7_680);

/// The sequence of the reference signals of symbol `l` in slot `number` (TS
/// 38.211, sections 7.4.1.1.1 and 7.4.1.3.1), two bits for each subcarrier.
/// Leaves out the first `skip` bits.
pub(crate) fn signs<const N: usize>(number: usize, l: usize, id: u32, skip: usize) -> [u8; N] {
    let init = (((14 * number + l + 1) as u64 * (2 * id as u64 + 1)) << 17) + 2 * id as u64;
    let mut sequence = Gold::new(init as u32 & 0x7fff_ffff);
    sequence.skip_bits(skip);
    let mut out = [0; N];
    for two in out.chunks_mut(2) {
        let bits = sequence.next_bits().to_le_bytes();
        two.iter_mut().zip(bits).for_each(|(o, b)| *o = b);
    }
    out
}

/// Right shift that brings products of a sample and a channel of mean power
/// `power` to soft bits between 16 and 32, so that sums of a few fit a byte.
pub(crate) fn soft_shift(power: u32) -> u32 {
    power.max(1).ilog2().saturating_sub(4)
}

/// Changes the signs of the first `bits` values of `soft`, a multiple of 8, by
/// the next bits of `sequence`. What follows them in their last vector may
/// change too.
pub(crate) fn descramble(soft: &mut [Bytes], bits: usize, sequence: &mut Gold) {
    let mut bytes = bits / 8;
    for part in soft[..bits.div_ceil(16)].chunks_mut(16) {
        let mut signs = [[0u8; 2]; 16];
        let signs = &mut signs[..part.len()];
        for pair in signs.iter_mut() {
            if bytes >= 2 {
                *pair = sequence.next_bits().to_le_bytes();
                bytes -= 2;
            } else if bytes == 1 {
                pair[0] = sequence.next_byte();
                bytes = 0;
            }
        }
        kernel::flip(part, signs);
    }
}
