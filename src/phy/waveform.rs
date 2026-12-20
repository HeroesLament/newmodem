//! The shape of the signal the phone works in: subcarrier spacing, transform
//! size and how many resource blocks it covers (TS 38.211, sections 4.2, 4.3
//! and 5.3.1).
//!
//! Which one a cell uses is learnt at run time, from its MIB and SIB1. The
//! memory for it is fixed when the library is built: [`MAX_FFT`] and
//! [`MAX_BLOCKS`] are the largest it can take.

/// Distance between subcarriers (numerology).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spacing {
    /// 15 kHz, numerology 0: 1 ms slots.
    Khz15,
    /// 30 kHz, numerology 1: 0.5 ms slots.
    Khz30,
}

impl Spacing {
    /// The numerology, μ.
    pub const fn mu(self) -> u32 {
        match self {
            Self::Khz15 => 0,
            Self::Khz30 => 1,
        }
    }

    /// The distance, in hertz.
    pub const fn hz(self) -> u32 {
        15_000 << self.mu()
    }
}

/// Largest transform the build has memory for.
#[cfg(feature = "esp32s3")]
pub const MAX_FFT: usize = 512;
/// Largest transform the build has memory for.
#[cfg(not(feature = "esp32s3"))]
pub const MAX_FFT: usize = 1024;

/// Most resource blocks the build has memory for.
#[cfg(feature = "esp32s3")]
pub const MAX_BLOCKS: usize = 25;
/// Most resource blocks the build has memory for.
#[cfg(not(feature = "esp32s3"))]
pub const MAX_BLOCKS: usize = 52;

/// Most subcarriers.
pub const MAX_WIDTH: usize = 12 * MAX_BLOCKS;
/// Most samples in a slot: 15 transforms' worth, whatever the spacing.
pub const MAX_SLOT: usize = 15 * MAX_FFT;

const _: () = assert!(MAX_FFT.is_power_of_two() && MAX_FFT >= 512);
const _: () = assert!(MAX_WIDTH <= MAX_FFT * 13 / 20);

/// Subcarriers per resource block.
pub const BLOCK: usize = 12;
/// Symbols in a slot, with the normal cyclic prefix.
pub const SYMBOLS: usize = 14;

/// The shape of the signal: spacing, transform size and resource blocks.
///
/// The transform is the smallest power of two, from 512, that keeps the
/// blocks inside 65% of it, as base stations do: 25 blocks at 15 kHz in 512
/// points (7.68 MS/s), 52 in 1024 (15.36 MS/s), 106 in 2048.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Waveform {
    spacing: Spacing,
    log2: u8,
    blocks: u16,
}

impl Waveform {
    /// 5 MHz at 15 kHz: 25 blocks, 512 points, 7.68 MS/s.
    pub const NARROW: Self = Self { spacing: Spacing::Khz15, log2: 9, blocks: 25 };

    /// `blocks` resource blocks at `spacing`, if the build has room for them.
    pub const fn new(spacing: Spacing, blocks: usize) -> Option<Self> {
        if blocks == 0 || blocks > MAX_BLOCKS {
            return None;
        }
        let needed = (BLOCK * blocks * 20).div_ceil(13);
        let fft = if needed < 512 { 512 } else { needed.next_power_of_two() };
        if fft > MAX_FFT {
            return None;
        }
        Some(Self { spacing, log2: fft.trailing_zeros() as u8, blocks: blocks as u16 })
    }

    /// The waveform as the build can have it. A build with room for the
    /// narrow one only has that one, and the compiler can then work out
    /// everything that depends on it beforehand.
    #[inline(always)]
    pub const fn fixed(self) -> Self {
        if MAX_FFT == 512 && MAX_BLOCKS == 25 {
            Self::NARROW
        } else {
            self
        }
    }

    /// The subcarrier spacing.
    pub const fn spacing(self) -> Spacing {
        self.spacing
    }

    /// Resource blocks.
    pub const fn blocks(self) -> usize {
        self.blocks as usize
    }

    /// Subcarriers.
    pub const fn width(self) -> usize {
        BLOCK * self.blocks as usize
    }

    /// Points of the transform: samples of a symbol without its cyclic prefix.
    pub const fn fft(self) -> usize {
        1 << self.log2
    }

    /// Samples per second.
    pub const fn sample_rate_hz(self) -> u32 {
        self.spacing.hz() * self.fft() as u32
    }

    /// Samples in a slot.
    pub const fn slot(self) -> usize {
        15 * self.fft()
    }

    /// Slots in a frame of 10 ms.
    pub const fn slots_per_frame(self) -> usize {
        10 << self.spacing.mu()
    }

    /// Samples in a frame.
    pub const fn frame(self) -> usize {
        self.slot() * self.slots_per_frame()
    }

    /// Samples in the cyclic prefix of symbol `l` of a slot. Every half
    /// millisecond starts with a slightly longer one.
    pub const fn cp(self, l: usize) -> usize {
        if l % self.long_every() == 0 {
            self.normal_cp() + self.longer_by()
        } else {
            self.normal_cp()
        }
    }

    /// Where symbol `l` starts in its slot, at its cyclic prefix.
    pub const fn symbol_start(self, l: usize) -> usize {
        l * (self.fft() + self.normal_cp()) + l.div_ceil(self.long_every()) * self.longer_by()
    }

    const fn normal_cp(self) -> usize {
        144 * self.fft() / 2048
    }

    const fn longer_by(self) -> usize {
        (16 << self.spacing.mu()) * self.fft() / 2048
    }

    /// Symbols from one longer prefix to the next: half a millisecond.
    const fn long_every(self) -> usize {
        7 << self.spacing.mu()
    }

    /// Samples in one step of the timing advance, 16 * 64 Tc at any
    /// spacing (TS 38.213, section 4.2).
    pub const fn timing_step(self) -> i64 {
        self.fft() as i64 / 128
    }

    /// Hertz between the transform's bins: the spacing.
    pub const fn bin_hz(self) -> u32 {
        self.spacing.hz()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn narrow_is_what_the_library_always_used() {
        let w = Waveform::NARROW;
        assert_eq!(Waveform::new(Spacing::Khz15, 25), Some(w));
        assert_eq!((w.fft(), w.sample_rate_hz(), w.slot(), w.width()), (512, 7_680_000, 7_680, 300));
        assert_eq!((w.cp(0), w.cp(1), w.cp(7), w.cp(13)), (40, 36, 40, 36));
        assert_eq!(w.symbol_start(14), w.slot());
    }

    #[test]
    fn sizes_follow_the_base_stations() {
        let at = |s, b| Waveform::new(s, b).map(|w| (w.fft(), w.sample_rate_hz()));
        assert_eq!(at(Spacing::Khz15, 52), Some((1024, 15_360_000)));
        assert_eq!(at(Spacing::Khz30, 24), Some((512, 15_360_000)));
        assert_eq!(at(Spacing::Khz30, 51), Some((1024, 30_720_000)));
        assert_eq!(at(Spacing::Khz15, MAX_BLOCKS + 1), None);
    }

    #[test]
    fn slots_add_up_at_both_spacings() {
        for w in [Waveform::new(Spacing::Khz15, 52), Waveform::new(Spacing::Khz30, 51)].into_iter().flatten() {
            assert_eq!(w.symbol_start(SYMBOLS), w.slot());
            assert_eq!(w.frame() as u32 * 100, w.sample_rate_hz());
        }
        let w = Waveform::new(Spacing::Khz30, 51).unwrap();
        assert_eq!((w.cp(0), w.cp(1), w.cp(7)), (88, 72, 72));
    }
}
