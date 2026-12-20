//! From subcarriers to the samples of an uplink burst.

use super::fft::{self, Symbol};
use super::grid::{symbol_start, Row, Tuning};
use super::kernel::{self, Lanes};
use super::{Waveform, MAX_FFT};
use crate::radio::Sample;

/// Largest part of a subcarrier. Reference symbols and answers have it; data
/// is a little smaller. A full channel then comes to a seventh of full scale,
/// which leaves room for its peaks.
pub(crate) const AMPLITUDE: i16 = 11_585;
/// Halvings on the way from subcarriers to samples, the same for all symbols.
const HALVINGS: i32 = 6;

/// Writes symbols into a burst that covers one slot.
pub struct Modulator<'a> {
    burst: &'a mut [Sample],
    tuning: Tuning,
    /// Not filled in before the first symbol: that would take longer than
    /// making one.
    symbols: core::mem::MaybeUninit<[Symbol; 2]>,
    ready: bool,
    tell: &'a dyn Fn(usize),
}

impl<'a> Modulator<'a> {
    /// The burst starts with the slot, and on a multiple of 16 bytes.
    ///
    /// # Panics
    /// If it is shorter than a slot.
    pub fn new(burst: &'a mut [Sample], tuning: Tuning) -> Self {
        assert!(burst.len() >= tuning.wave.slot());
        Self { burst, tuning, symbols: core::mem::MaybeUninit::uninit(), ready: false, tell: &|_| () }
    }

    /// Has `tell` called after every symbol, with the sample that it ends at.
    pub fn telling(self, tell: &'a dyn Fn(usize)) -> Self {
        Self { burst: self.burst, tuning: self.tuning, symbols: core::mem::MaybeUninit::uninit(), ready: false, tell }
    }

    /// Writes symbol `l`, with its prefix.
    ///
    /// # Panics
    /// If the slot has no such symbol.
    pub fn symbol(&mut self, row: &Row, l: usize) {
        let wave = self.tuning.wave;
        let [x, other] = Self::ready(&mut self.symbols, &mut self.ready);
        let (used, rest) = x.vectors_mut().split_at_mut(wave.width() / 4);
        kernel::copy(&row.lanes()[..wave.width() / 4], used);
        kernel::zero(rest);
        // With the parts swapped before and after, the transform turns the
        // other way. In between everything is its own mirror image, so that
        // this is the receiver's table and phase.
        swap(x, wave);
        let done = fft::forward_with(x, other, wave.fft()) as i32;
        fft::synthesize(x, wave, self.tuning.phase(l), HALVINGS - done, other);
        let end = place(other, wave, l, self.burst);
        (self.tell)(end);
    }
}

impl Modulator<'_> {
    /// The working space, with numbers in it.
    #[allow(unsafe_code)]
    fn ready<'s>(symbols: &'s mut core::mem::MaybeUninit<[Symbol; 2]>, ready: &mut bool) -> &'s mut [Symbol; 2] {
        if !*ready {
            // SAFETY: room for two symbols, which are vectors without gaps, and
            // aligned as such.
            let vectors =
                unsafe { core::slice::from_raw_parts_mut(symbols.as_mut_ptr().cast::<Lanes>(), 2 * MAX_FFT / 4) };
            kernel::zero(vectors);
            *ready = true;
        }
        // SAFETY: filled in above, now or before.
        unsafe { symbols.assume_init_mut() }
    }

    /// [`symbol`](Self::symbol) with the count of `clock` after each of its
    /// steps, for finding out where the time goes.
    #[doc(hidden)]
    pub fn symbol_timed(&mut self, row: &Row, l: usize, clock: &dyn Fn() -> u32) -> [u32; 7] {
        let mut t = [clock(); 7];
        let wave = self.tuning.wave;
        let [x, other] = Self::ready(&mut self.symbols, &mut self.ready);
        let (used, rest) = x.vectors_mut().split_at_mut(wave.width() / 4);
        kernel::copy(&row.lanes()[..wave.width() / 4], used);
        kernel::zero(rest);
        t[1] = clock();
        swap(x, wave);
        t[2] = clock();
        let done = fft::forward_with(x, other, wave.fft()) as i32;
        t[3] = clock();
        fft::synthesize(x, wave, self.tuning.phase(l), HALVINGS - done, other);
        t[4] = clock();
        t[5] = clock();
        place(other, wave, l, self.burst);
        t[6] = clock();
        t
    }
}

/// Swaps the two parts of every sample of a symbol of `wave`.
fn swap(x: &mut Symbol, wave: Waveform) {
    if super::MAX_FFT == super::FFT_SIZE || wave.fft() == super::FFT_SIZE {
        kernel::swap(x);
    } else {
        x.0[..wave.fft()].iter_mut().for_each(|s| *s = Sample::new(s.im, s.re));
    }
}

/// Copies symbol `l` of `wave` from `samples` into `burst`, with its prefix.
/// Returns the sample it ends at.
fn place(samples: &Symbol, wave: Waveform, l: usize, burst: &mut [Sample]) -> usize {
    let (n, body, cp) = (wave.fft(), symbol_start(wave, l), wave.cp(l));
    // All of these are multiples of four samples.
    kernel::copy(super::vectors(&samples.0[n - cp..n]), super::vectors_mut(&mut burst[body - cp..body]));
    kernel::copy(super::vectors(&samples.0[..n]), super::vectors_mut(&mut burst[body..body + n]));
    body + n
}

/// First sample of symbol `l` of a slot of `wave`, with its prefix.
pub(crate) const fn start(wave: Waveform, l: usize) -> usize {
    wave.symbol_start(l)
}

/// Samples of the symbols in `symbols` of a slot of `wave`.
pub(crate) const fn slot_samples(wave: Waveform, symbols: core::ops::Range<usize>) -> core::ops::Range<usize> {
    wave.symbol_start(symbols.start)..wave.symbol_start(symbols.end)
}
