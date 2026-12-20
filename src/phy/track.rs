//! Follows how far a cell is from the radio's tuning.
//!
//! One synchronisation block tells the offset to within some hundred hertz.
//! [`Tracker`] averages what they say, and the receiver corrects by that
//! average. The radio itself is only tuned again when the average has gone
//! further than [`LIMIT_HZ`], because that costs milliseconds; as it then
//! starts near zero, noise cannot make it go back and forth.

use super::grid::Tuning;
use super::Waveform;
use crate::radio::SampleTime;

/// The average may go this far before the radio is tuned again.
pub const LIMIT_HZ: i32 = 1_000;
/// The average moves by one part in this many of each new difference, once
/// it has seen as many.
const MEMORY: i32 = 8;
/// A measurement this far from the average is not believed...
const OUTLIER_HZ: i32 = 2_000;
/// ...unless this many come in a row.
const OUTLIERS: u8 = 3;

/// See the [module](self).
#[derive(Clone, Copy, Debug, Default)]
pub struct Tracker {
    tuned_khz: i32,
    /// Offset from the tuning, in sixteenths of a hertz.
    average: i32,
    seen: i32,
    outliers: u8,
}

impl Tracker {
    /// A tracker for a radio tuned `tuned_khz` above the cell's nominal
    /// frequency.
    pub const fn new(tuned_khz: i32) -> Self {
        Self { tuned_khz, average: 0, seen: 0, outliers: 0 }
    }

    /// Takes in that the cell was measured `offset_hz` above the tuning.
    /// Returns the new tuning if the radio has to change it.
    pub fn measured(&mut self, offset_hz: i32) -> Option<i32> {
        if self.seen > 0 && (offset_hz - self.offset_hz()).abs() > OUTLIER_HZ {
            self.outliers += 1;
            if self.outliers < OUTLIERS {
                return None;
            }
            // It is the average that is wrong.
            self.seen = 0;
        }
        self.outliers = 0;
        self.seen = (self.seen + 1).min(MEMORY);
        self.average += (offset_hz * 16 - self.average) / self.seen;
        if self.offset_hz().abs() <= LIMIT_HZ {
            return None;
        }
        let steps = (self.offset_hz() + 500).div_euclid(1_000);
        self.average -= steps * 16_000;
        self.tuned_khz += steps;
        Some(self.tuned_khz)
    }

    /// How much higher the cell is than the radio is tuned now.
    pub const fn offset_hz(&self) -> i32 {
        self.average / 16
    }

    /// How much higher the cell is than its nominal frequency by the radio's
    /// crystal.
    pub const fn total_hz(&self) -> i32 {
        self.tuned_khz * 1_000 + self.offset_hz()
    }

    /// How many ticks of the radio's clock pass while `ticks` pass at the
    /// cell, whose nominal frequency is `centre_hz`. Both clocks are taken to
    /// run from the same crystals as the radios.
    pub const fn ticks(&self, ticks: u64, centre_hz: u32) -> u64 {
        (ticks as i64 - ticks as i64 * self.total_hz() as i64 / centre_hz as i64) as u64
    }
}

/// A measurement, and how far to trust it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measured {
    /// What was measured.
    pub value: i32,
    /// The mean square of the error to expect, in 256ths of the square of the
    /// whole unit, which is a hertz or a sample.
    pub variance: i32,
}

/// How far off a receiver was, as a data block it could read tells. A part is
/// missing if interference left too little to tell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Miss {
    /// How much higher the cell is than was taken for granted, in sixteenths of
    /// a hertz.
    pub frequency: Option<Measured>,
    /// How much later than needed the recording started, in 256ths of a sample,
    /// with a minus if it started too early.
    pub late: Option<Measured>,
}

/// Something that is followed: what it is thought to be, and how sure that is.
/// Takes in measurements by how much they can be trusted against that, as a
/// Kalman filter does.
#[derive(Clone, Copy, Debug)]
struct Followed {
    /// As in [`Measured`].
    variance: i64,
    /// It may change, so it never is surer than that.
    least: i64,
    /// Steps of the value in the whole unit.
    steps: i64,
}

impl Followed {
    /// How far to move for a measurement that is `value` away.
    fn step(&mut self, measured: &Measured) -> i64 {
        let value = measured.value as i64;
        // If it is further away than both can explain, it is most likely
        // wrong.
        let far = value * value * 256 / (self.steps * self.steps) / 8 - self.variance;
        let variance = far.max(measured.variance as i64).max(1);
        let step = value * self.variance / (self.variance + variance);
        self.variance = (self.variance * variance / (self.variance + variance)).max(self.least);
        step
    }
}

/// The cell's slots on the clock of the radio, and the cell's frequency.
///
/// Both clocks run from the same crystals as the radios, so a cell that is
/// too high in frequency also has slots that are too short.
#[derive(Clone, Copy, Debug)]
pub struct Pace {
    centre_hz: u32,
    /// The signal the radio samples, which sets the length of a slot.
    wave: Waveform,
    /// A slot, and when it started, in 256ths of a sample.
    slot: u64,
    start: i64,
    /// Offset of the cell in sixteenths of a hertz.
    offset: i32,
    time: Followed,
    frequency: Followed,
}

impl Pace {
    /// For a cell whose `frame` starts at `start`, and which is `offset_hz`
    /// higher than the radio is tuned. `centre_hz` is its nominal frequency.
    pub const fn new(centre_hz: u32, frame: u16, start: i64, offset_hz: i32) -> Self {
        Self::in_wave(centre_hz, frame, start, offset_hz, Waveform::NARROW)
    }

    /// [`new`](Self::new) for a radio that samples `wave`.
    pub const fn in_wave(centre_hz: u32, frame: u16, start: i64, offset_hz: i32, wave: Waveform) -> Self {
        Self {
            centre_hz,
            wave,
            slot: wave.slots_per_frame() as u64 * frame as u64,
            start: start * 256,
            offset: offset_hz * 16,
            // The search is right to within 3 samples and 200 Hz.
            time: Followed { variance: 9 << 8, least: 1 << 6, steps: 256 },
            frequency: Followed { variance: 40_000 << 8, least: 200 << 8, steps: 16 },
        }
    }

    /// Start of slot `n`, in 256ths of a sample.
    const fn exact(&self, n: u64) -> i64 {
        let length = (n as i64 - self.slot as i64) * 256 * self.wave.slot() as i64;
        self.start + length - length / 16 * self.offset as i64 / self.centre_hz as i64
    }

    /// `offset` samples after the start of slot `n`.
    pub fn slot(&self, n: u64, offset: i64) -> SampleTime {
        SampleTime((((self.exact(n) + 128) >> 8) + offset).max(0) as u64)
    }

    /// The first slot that starts after `time`.
    pub fn after(&self, time: SampleTime) -> u64 {
        let slots = (time.0 as i64 - (self.start >> 8)).div_euclid(self.wave.slot() as i64);
        let mut n = (self.slot as i64 + slots).max(0) as u64;
        while self.slot(n, 0) <= time {
            n += 1;
        }
        n
    }

    /// The same for a radio that samples `wave` from now on: the times are
    /// counted again at its rate. Only spacings the same as before keep the
    /// slot numbers right.
    pub fn in_new_wave(self, wave: Waveform) -> Self {
        let (old, new) = (self.wave.sample_rate_hz() as i128, wave.sample_rate_hz() as i128);
        let scale = |x: i64| (x as i128 * new / old) as i64;
        let variance = |x: i64| (x as i128 * new * new / (old * old)).max(1) as i64;
        let time = Followed { variance: variance(self.time.variance), ..self.time };
        Self { wave, start: scale(self.start), time, ..self }
    }

    /// The signal the radio samples.
    pub const fn wave(&self) -> Waveform {
        self.wave
    }

    /// For the receiver and the transmitter.
    pub const fn tuning(&self) -> Tuning {
        Tuning { centre_hz: self.centre_hz, offset_hz: self.offset >> 4, wave: self.wave }
    }

    /// Takes in what a block in slot `n` told.
    pub fn correct(&mut self, n: u64, miss: &Miss) {
        (self.start, self.slot) = (self.exact(n), n);
        if let Some(late) = &miss.late {
            // The recording came late, so the slot starts later than thought.
            self.start -= self.time.step(late);
        }
        if let Some(frequency) = &miss.frequency {
            self.offset += self.frequency.step(frequency) as i32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Noise of up to 600 Hz either way.
    fn noise(i: i32) -> i32 {
        (i * 7_919).rem_euclid(1_201) - 600
    }

    #[test]
    fn settles_and_stays() {
        let mut tracker = Tracker::new(-8);
        let (mut tuned, mut changes) = (-8, 0);
        for i in 0..1_000 {
            if let Some(khz) = tracker.measured(-7_400 - tuned * 1_000 + noise(i)) {
                tuned = khz;
                changes += 1;
            }
            assert!(i < 20 || (tracker.total_hz() + 7_400).abs() < 400, "{i}: {tracker:?}");
        }
        assert!(changes <= 1, "{changes}");
    }

    #[test]
    fn follows_a_drift_without_hunting() {
        let mut tracker = Tracker::new(0);
        let (mut tuned, mut changes) = (0, 0);
        for i in 0..4_000 {
            let cell = 2 * i;
            if let Some(khz) = tracker.measured(cell - tuned * 1_000 + noise(i)) {
                (tuned, changes) = (khz, changes + 1);
            }
        }
        assert!((tracker.total_hz() - 8_000).abs() < 400 && changes <= 9, "{changes} {tracker:?}");
    }

    #[test]
    fn ignores_one_wild_measurement() {
        let mut tracker = Tracker::new(0);
        (0..10).for_each(|_| _ = tracker.measured(100));
        assert_eq!(tracker.measured(4_900), None);
        assert_eq!(tracker.offset_hz(), 100);
        assert_eq!((0..3).filter_map(|_| tracker.measured(4_900)).next(), Some(5));
    }

    #[test]
    fn a_fast_clock_counts_more_ticks() {
        let mut tracker = Tracker::new(-7);
        tracker.measured(-500);
        // 7.5 kHz of 2.5 GHz are 3 parts in a million.
        assert_eq!(tracker.ticks(1_000_000_000, 2_500_000_000), 1_000_003_000);
    }

    #[test]
    fn slots_keep_the_pace_of_the_cell() {
        // 7.5 kHz of 2.5 GHz are 3 parts in a million.
        let pace = Pace::new(2_500_000_000, 10, 5_000, 7_500);
        assert_eq!(pace.slot(100, -8).0, 4_992);
        let hour = 3_600_000;
        assert_eq!(pace.slot(100 + hour, 0).0, 5_000 + hour * 7_680 - hour * 7_680 * 3 / 1_000_000);
        for n in [100, 101, 5_000_000] {
            assert_eq!(pace.after(pace.slot(n, 0)), n + 1);
            assert_eq!(pace.after(pace.slot(n, -1)), n);
        }
    }

    #[test]
    fn one_wild_block_does_not_lead_astray() {
        let mut pace = Pace::new(2_489_000_000, 0, 0, 300);
        let measured = |value, variance| Some(Measured { value, variance: variance << 8 });
        for n in 0..5 {
            // Right is 0 Hz, and 2 samples later.
            let hz = measured(-pace.offset, 900);
            let late = measured(pace.exact(n) as i32 - (n as i32 * 7_680 + 2) * 256, 1);
            pace.correct(n, &Miss { frequency: hz, late });
        }
        let close =
            |pace: &Pace| pace.tuning().offset_hz.abs() < 30 && (pace.slot(5, 0).0 as i64 - 5 * 7_680 - 2).abs() <= 1;
        assert!(close(&pace), "{pace:?}");
        pace.correct(5, &Miss { frequency: measured(16 * 900, 1_000), late: measured(12 * 256, 1) });
        assert!(close(&pace), "{pace:?}");
    }
}
