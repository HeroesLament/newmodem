//! From subcarriers to the samples of an uplink burst.

use super::fft::{self, root, Symbol};
use super::grid::{symbol_start, Row, Tuning, WIDTH};
use super::kernel::{self, Lanes};
use super::{CP, CP_LONG, FFT_SIZE, SAMPLE_RATE_HZ, SLOT};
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
        assert!(burst.len() >= SLOT);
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
        let [x, other] = Self::ready(&mut self.symbols, &mut self.ready);
        let (used, rest) = x.vectors_mut().split_at_mut(WIDTH / 4);
        kernel::copy(row.lanes(), used);
        kernel::zero(rest);
        // With the parts swapped before and after, the transform turns the
        // other way. In between everything is its own mirror image, so that
        // this is the receiver's table and phase.
        kernel::swap(x);
        let done = fft::forward_with(x, other) as i32;
        synthesize(x, &fft::TURNED, self.tuning.phase(l), HALVINGS - done, other);
        let (body, cp) = (symbol_start(l), prefix(l));
        // All of these are multiples of four samples.
        kernel::copy(super::vectors(&other.0[FFT_SIZE - cp..]), super::vectors_mut(&mut self.burst[body - cp..body]));
        kernel::copy(other.vectors(), super::vectors_mut(&mut self.burst[body..body + FFT_SIZE]));
        (self.tell)(body + FFT_SIZE);
    }
}

impl Modulator<'_> {
    /// The working space, with numbers in it.
    #[allow(unsafe_code)]
    fn ready<'s>(symbols: &'s mut core::mem::MaybeUninit<[Symbol; 2]>, ready: &mut bool) -> &'s mut [Symbol; 2] {
        if !*ready {
            // SAFETY: room for two symbols, which are vectors without gaps, and
            // aligned as such.
            let vectors = unsafe { core::slice::from_raw_parts_mut(symbols.as_mut_ptr().cast::<Lanes>(), 2 * FFT_SIZE / 4) };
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
        let [x, other] = Self::ready(&mut self.symbols, &mut self.ready);
        let (used, rest) = x.vectors_mut().split_at_mut(WIDTH / 4);
        kernel::copy(row.lanes(), used);
        kernel::zero(rest);
        t[1] = clock();
        kernel::swap(x);
        t[2] = clock();
        let done = fft::forward_with(x, other) as i32;
        t[3] = clock();
        let (table, r, bits) = (&fft::TURNED, root(self.tuning.phase(l)), [15, (14 + HALVINGS - done) as u32]);
        kernel::turn(x, table, &r, bits, other);
        t[4] = clock();
        kernel::swap(other);
        t[5] = clock();
        let (body, cp) = (symbol_start(l), prefix(l));
        kernel::copy(super::vectors(&other.0[FFT_SIZE - cp..]), super::vectors_mut(&mut self.burst[body - cp..body]));
        kernel::copy(other.vectors(), super::vectors_mut(&mut self.burst[body..body + FFT_SIZE]));
        t[6] = clock();
        t
    }
}

/// Last step of a transform from frequency to time: multiplies by `table`,
/// which has 14 fraction bits, and by the root at `phase`, halves `halvings`
/// times and swaps the parts.
pub(crate) fn synthesize(x: &Symbol, table: &Symbol, phase: i32, halvings: i32, out: &mut Symbol) {
    // The table takes one, so that no product can overflow.
    let bits = [15, (14 + halvings) as u32];
    kernel::turn(x, table, &root(phase), bits, out);
    kernel::swap(out);
}

/// Samples in the cyclic prefix of symbol `l`.
const fn prefix(l: usize) -> usize {
    if l % 7 == 0 { CP_LONG } else { CP }
}

/// First sample of symbol `l` of a slot, with its prefix.
pub(crate) const fn start(l: usize) -> usize {
    symbol_start(l) - prefix(l)
}

const _: () = assert!(SAMPLE_RATE_HZ as usize == 1000 * SLOT);
