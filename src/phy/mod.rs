//! Physical layer, after 3GPP TS 38.211, 38.212 and 38.213.

pub mod arfcn;
pub mod crc;
pub mod fft;
pub mod gold;
pub mod grid;
pub mod kernel;
pub mod ldpc;
pub mod math;
pub mod pbch;
pub mod pdcch;
pub mod pdsch;
pub mod polar;
pub mod prach;
mod prach_tables;
pub mod pucch;
pub mod pusch;
pub mod resample;
pub mod search;
pub mod ssb;
#[cfg(test)]
pub(crate) mod testgen;
pub mod track;
pub mod uplink;
pub mod upsample;
pub mod waveform;

pub use waveform::{Spacing, Waveform, MAX_BLOCKS, MAX_FFT, MAX_SLOT, MAX_WIDTH};

use crate::radio::Sample;
use kernel::Lanes;

/// Sample rate of the whole library.
pub const SAMPLE_RATE_HZ: u32 = 7_680_000;
/// Distance between subcarriers.
pub const SUBCARRIER_HZ: u32 = 15_000;
/// Samples in an OFDM symbol, without its cyclic prefix.
pub const FFT_SIZE: usize = 512;
/// Samples in the cyclic prefix of all symbols but the first of a half
/// millisecond, which has [`CP_LONG`].
pub const CP: usize = 36;
/// Samples in the longer cyclic prefix of symbols 0 and 7.
pub const CP_LONG: usize = 40;
/// Samples in a slot (1 ms).
pub const SLOT: usize = 7_680;
/// Samples in a frame (10 ms).
pub const FRAME: usize = 10 * SLOT;

/// How far into the cyclic prefix the transform starts, to be safe from a
/// timing estimate that is a little late.
pub const EARLY: usize = 8;

/// Physical cell identity, 0 to 1007.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pci(u16);

impl Pci {
    /// Returns the identity, or `None` above 1007.
    pub const fn new(id: u16) -> Option<Self> {
        if id < 1008 {
            Some(Self(id))
        } else {
            None
        }
    }

    /// Puts the identity together from the two synchronisation signals:
    /// `nid1` (0 to 335) from the secondary, `nid2` (0 to 2) from the primary.
    pub(crate) const fn from_sync(nid1: u16, nid2: u16) -> Self {
        Self(3 * nid1 + nid2)
    }

    /// The number itself.
    pub const fn get(self) -> u16 {
        self.0
    }
}

/// Memory that starts on a multiple of 16 bytes, as vector units need it.
#[derive(Clone, Copy, Debug)]
#[repr(C, align(16))]
pub struct Aligned<T>(pub T);

/// Samples as vectors of four.
///
/// # Panics
/// If they do not fill whole vectors or do not start on a multiple of 16
/// bytes.
#[allow(unsafe_code)]
pub(crate) fn vectors(x: &[Sample]) -> &[Lanes] {
    assert!(x.len() % 4 == 0 && x.as_ptr().addr() % 16 == 0);
    // SAFETY: four samples are eight `i16` in a row, and the alignment has just
    // been checked.
    unsafe { core::slice::from_raw_parts(x.as_ptr().cast(), x.len() / 4) }
}

/// See [`vectors`].
#[allow(unsafe_code)]
pub(crate) fn vectors_mut(x: &mut [Sample]) -> &mut [Lanes] {
    assert!(x.len() % 4 == 0 && x.as_ptr().addr() % 16 == 0);
    // SAFETY: as above.
    unsafe { core::slice::from_raw_parts_mut(x.as_mut_ptr().cast(), x.len() / 4) }
}

/// Sets samples to zero, faster than one by one where they fill vectors.
#[allow(unsafe_code)]
pub fn silence(x: &mut [Sample]) {
    // SAFETY: four samples are eight `i16` in a row, and any bits are numbers.
    let (before, whole, after) = unsafe { x.align_to_mut::<Lanes>() };
    before.fill(Sample::ZERO);
    kernel::zero(whole);
    after.fill(Sample::ZERO);
}

/// Vectors as samples.
#[allow(unsafe_code)]
pub(crate) fn samples(x: &[Lanes]) -> &[Sample] {
    // SAFETY: the reverse of [`vectors`]; the alignment only gets smaller.
    unsafe { core::slice::from_raw_parts(x.as_ptr().cast(), 4 * x.len()) }
}

/// Samples as their parts, one after the other.
#[allow(unsafe_code)]
pub(crate) fn parts(x: &[Sample]) -> &[i16] {
    // SAFETY: a sample is two `i16` in a row, by its `repr`.
    unsafe { core::slice::from_raw_parts(x.as_ptr().cast(), 2 * x.len()) }
}
