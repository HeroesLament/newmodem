//! What the phone needs from a radio.
//!
//! The interface is made of timed bursts and not of a stream, because the
//! ESP32-S3 can only record into, or play from, one block of memory at a
//! time. A radio that can stream fits too; the reverse would not hold.

use core::ops::{Add, Range, Sub};

/// One complex sample. Full scale is the whole `i16` range; a front end with
/// fewer bits puts them at the top.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct Sample {
    /// In-phase part.
    pub re: i16,
    /// Quadrature part.
    pub im: i16,
}

impl Sample {
    /// A silent sample.
    pub const ZERO: Self = Self { re: 0, im: 0 };

    /// Builds a sample from its two parts.
    pub const fn new(re: i16, im: i16) -> Self {
        Self { re, im }
    }
}

/// A point on the radio's clock, counted in samples at
/// [`SAMPLE_RATE_HZ`](crate::phy::SAMPLE_RATE_HZ).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct SampleTime(pub u64);

impl Add<u64> for SampleTime {
    type Output = Self;
    fn add(self, samples: u64) -> Self {
        Self(self.0 + samples)
    }
}

impl Sub for SampleTime {
    type Output = u64;
    fn sub(self, earlier: Self) -> u64 {
        self.0 - earlier.0
    }
}

/// Longest burst a radio has to support, in samples (2.5 ms).
///
/// The ESP32-S3 records 46,080 samples without a gap, which is 2.88 ms at
/// its lowest rate of 16 MS/s.
pub const MAX_BURST: usize = 19_200;

/// A half-duplex radio. Its clock and its frequency come from one crystal, so
/// that a phone can tell the error of one from that of the other.
pub trait Radio {
    /// What can go wrong in the radio.
    type Error;

    /// The current time. A burst to be sent has to start after it.
    fn now(&self) -> SampleTime;

    /// The oldest sample that can still be received. Before [`now`](Self::now)
    /// for a radio that records without end and remembers some of it.
    fn earliest(&self) -> SampleTime {
        self.now()
    }

    /// Records `burst`, its first sample taken at `at`, and returns when it
    /// is complete.
    ///
    /// # Errors
    /// Fails if `at` is before [`earliest`](Self::earliest), if `burst` is longer than [`MAX_BURST`], or
    /// if the hardware fails.
    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Self::Error>;

    /// Queues `burst` so that its first sample leaves at `at`.
    ///
    /// # Errors
    /// Fails if `at` has passed, if `burst` is longer than [`MAX_BURST`], or
    /// if the hardware fails.
    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Self::Error>;

    /// Like [`transmit`](Self::transmit) for `slot[range]`, which `make` writes
    /// first, from the front to the back. It tells how many samples of `slot`
    /// are done, so that a radio that is in a hurry can start on those. Nothing
    /// is sent if it returns false.
    ///
    /// # Errors
    /// Fails as [`transmit`](Self::transmit) does.
    #[allow(clippy::type_complexity)]
    fn transmit_as_made(
        &mut self,
        at: SampleTime,
        slot: &mut [Sample],
        range: Range<usize>,
        make: &mut dyn FnMut(&mut [Sample], &dyn Fn(usize)) -> bool,
    ) -> Result<(), Self::Error> {
        if make(slot, &|_| ()) {
            self.transmit(at, &slot[range])
        } else {
            Ok(())
        }
    }

    /// Sends `decibels` stronger than it did at first, or weaker if negative,
    /// as near as it can. Returns how many decibels are left up to its
    /// strongest, or `None` if its power cannot be changed.
    fn power(&mut self, decibels: i16) -> Option<i8> {
        let _ = decibels;
        None
    }

    /// Tunes to about `offset_hz` above the nominal frequency, for both ways, to
    /// make up for the crystal. From then on the clock counts as if the crystal
    /// had been corrected too. False if this radio cannot be tuned.
    ///
    /// # Errors
    /// Fails if the hardware does.
    fn tune(&mut self, offset_hz: i32) -> Result<bool, Self::Error> {
        let _ = offset_hz;
        Ok(false)
    }

    /// How far above the nominal frequency the radio is tuned.
    fn offset_hz(&self) -> i32 {
        0
    }
}
