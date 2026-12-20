//! Vector instructions of the ESP32-S3: eight registers of 128 bits.
//!
//! The compiler does not use these registers by itself, so nothing has to be
//! declared as overwritten but the shift amount and the loop counter. They
//! belong to a coprocessor: the host has to have it switched on, as ESP-IDF
//! does on first use.

use core::arch::asm;

use super::super::fft::{Order, Roots, Symbol, ROOT_BITS};
use super::super::resample::{Bias, Phase};
use super::super::upsample::{self, REACH};
use super::super::FFT_SIZE;
use crate::radio::Sample;

use super::{Bytes, Check, Lanes, Peak, LANES};

/// Samples in a vector.
const COMPLEX: usize = LANES / 2;

/// See [`super::portable::peak`].
pub fn peak(x: &Symbol) -> Peak {
    let mut n = FFT_SIZE / COMPLEX - 1;
    // SAFETY: reads exactly the symbol, aligned to 16 bytes by its type.
    unsafe {
        asm!(
            "ee.zero.q q6",
            "ee.zero.q q7",
            "ee.vld.128.ip q0, {x}, 16",
            "loopnez {n}, 2f",
            "ee.vmax.s16 q6, q6, q0",
            "ee.vmin.s16.ld.incp q0, {x}, q7, q7, q0",
            "2:",
            "ee.vmax.s16 q6, q6, q0",
            "ee.vmin.s16 q7, q7, q0",
            // The largest size: highest against lowest values, then the halves
            // of what is left against each other, three times.
            "ee.zero.q q0",
            "ee.vsubs.s16 q7, q0, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.movi.32.a q6, {n}, 0",
            "extui {n}, {n}, 0, 16",
            x = inout(reg) x.0.as_ptr() => _,
            n = inout(reg) n,
            options(nostack, readonly),
        );
    }
    Peak(n as u16)
}

/// See [`super::portable::stage`].
pub(crate) fn stage(x: &Symbol, y: &mut Symbol, roots: &Roots, shift: u32) -> Peak {
    const ONE: i16 = 1 << ROOT_BITS;
    let mut n = FFT_SIZE / 2 / COMPLEX - 1;
    let (sums, differences) = y.0.split_at_mut(FFT_SIZE / 2);
    // SAFETY: 64 turns read 64 x 32 bytes of `x` and 64 x 16 of `roots` and
    // write 64 x 16 to each half of `y`: all of them, to the end. Their types
    // align them to 16 bytes. The shift is below 32.
    unsafe {
        asm!(
            "wsr.sar {shift}",
            "ee.vldbc.16 q5, {one}",
            "ee.zero.q q6",
            "ee.zero.q q7",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {x}, 16",
            // All turns but the last load the next pairs on the side.
            "loopnez {n}, 2f",
            "ee.vld.128.ip q2, {w}, 16",
            // Pairs into first ones (q0) and second ones (q1).
            "ee.vunzip.32 q0, q1",
            "ee.vmul.s16.ld.incp q0, {x}, q3, q0, q5",
            "ee.cmul.s16 q4, q1, q2, 0",
            "ee.cmul.s16.ld.incp q1, {x}, q4, q1, q2, 1",
            "ee.vadds.s16 q2, q3, q4",
            "ee.vsubs.s16 q3, q3, q4",
            "ee.vmax.s16.st.incp q2, {s}, q6, q6, q2",
            "ee.vmin.s16 q7, q7, q2",
            "ee.vmax.s16.st.incp q3, {d}, q6, q6, q3",
            "ee.vmin.s16 q7, q7, q3",
            "2:",
            "ee.vld.128.ip q2, {w}, 16",
            "ee.vunzip.32 q0, q1",
            "ee.vmul.s16 q3, q0, q5",
            "ee.cmul.s16 q4, q1, q2, 0",
            "ee.cmul.s16 q4, q1, q2, 1",
            "ee.vadds.s16 q2, q3, q4",
            "ee.vsubs.s16 q3, q3, q4",
            "ee.vmax.s16.st.incp q2, {s}, q6, q6, q2",
            "ee.vmin.s16 q7, q7, q2",
            "ee.vmax.s16.st.incp q3, {d}, q6, q6, q3",
            "ee.vmin.s16 q7, q7, q3",
            // The largest size: highest against lowest values, then the halves
            // of what is left against each other, three times.
            "ee.zero.q q0",
            "ee.vsubs.s16 q7, q0, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.movi.32.a q6, {n}, 0",
            "extui {n}, {n}, 0, 16",
            shift = in(reg) ROOT_BITS + shift,
            one = in(reg) &ONE,
            n = inout(reg) n,
            x = inout(reg) x.0.as_ptr() => _,
            w = inout(reg) roots.0.as_ptr() => _,
            s = inout(reg) sums.as_mut_ptr() => _,
            d = inout(reg) differences.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
    Peak(n as u16)
}

/// See [`super::portable::weaker`].
pub fn weaker(a: &[Lanes], b: &[Lanes], out: &mut [Lanes]) {
    let n = out.len().min(a.len()).min(b.len());
    // SAFETY: `n` turns of 16 bytes stay within all three slices, which their
    // type aligns.
    unsafe {
        asm!(
            "ee.zero.q q7",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {a}, 16",
            "ee.vld.128.ip q1, {b}, 16",
            "ee.vmax.s16 q2, q0, q1",
            "ee.vmin.s16 q3, q0, q1",
            "ee.vsubs.s16 q2, q7, q2",
            "ee.vmax.s16 q3, q3, q2",
            "ee.vst.128.ip q3, {o}, 16",
            "2:",
            n = in(reg) n,
            a = inout(reg) a.as_ptr() => _,
            b = inout(reg) b.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::combine`].
pub fn combine(a: &[Lanes], b: &[Lanes], signs: &[Lanes], out: &mut [Lanes]) {
    let n = out.len().min(a.len()).min(b.len()).min(signs.len());
    // SAFETY: as in `weaker`, with four slices.
    unsafe {
        asm!(
            "wsr.sar {zero}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {a}, 16",
            "ee.vld.128.ip q1, {s}, 16",
            "ee.vld.128.ip q2, {b}, 16",
            "ee.vmul.s16 q0, q0, q1",
            "ee.vadds.s16 q0, q0, q2",
            "ee.vst.128.ip q0, {o}, 16",
            "2:",
            zero = in(reg) 0,
            n = in(reg) n,
            a = inout(reg) a.as_ptr() => _,
            b = inout(reg) b.as_ptr() => _,
            s = inout(reg) signs.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::join`].
pub fn join(a: &mut [Lanes], b: &[Lanes]) {
    let n = a.len().min(b.len());
    // SAFETY: as in `weaker`, with two slices.
    unsafe {
        asm!(
            "wsr.sar {zero}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {a}, 0",
            "ee.vld.128.ip q1, {b}, 16",
            "ee.vmul.s16 q0, q0, q1",
            "ee.vst.128.ip q0, {a}, 16",
            "2:",
            zero = in(reg) 0,
            n = in(reg) n,
            a = inout(reg) a.as_mut_ptr() => _,
            b = inout(reg) b.as_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::correlate`].
pub fn correlate(x: &[i16], reference: &[Lanes], shift: u32) -> i32 {
    assert!(x.len() >= (reference.len() + 1) * LANES);
    let sum;
    // SAFETY: the loads take whole aligned vectors, from the one that holds
    // the first value of `x` to the one that holds the last value needed or
    // the next, which is within `x` as checked above. Reading the rest of the
    // first vector stays within its 16 aligned bytes, so it cannot fault.
    unsafe {
        asm!(
            "ee.zero.accx",
            "ee.ld.128.usar.ip q0, {x}, 16",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q1, {x}, 16",
            "ee.vld.128.ip q3, {r}, 16",
            "ee.src.q.qup q2, q0, q1",
            "ee.vmulas.s16.accx q2, q3",
            "2:",
            "ee.srs.accx {sum}, {shift}, 0",
            x = inout(reg) x.as_ptr() => _,
            r = inout(reg) reference.as_ptr() => _,
            n = in(reg) reference.len(),
            shift = in(reg) shift,
            sum = lateout(reg) sum,
            options(nostack, readonly),
        );
    }
    sum
}

/// See [`super::portable::gather`].
pub fn gather(soft: &[Bytes], message: &[Bytes], rest: &mut [Bytes], checks: &mut [Check]) {
    let n = soft.len().min(message.len()).min(rest.len()).min(checks.len());
    // SAFETY: `n` turns of 16 bytes, 48 for the checks, stay within all
    // slices, which their types align.
    unsafe {
        asm!(
            "ee.zero.q q7",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {s}, 16",
            "ee.vld.128.ip q1, {m}, 16",
            "ee.vsubs.s8 q0, q0, q1",
            "ee.vst.128.ip q0, {r}, 16",
            "ee.vsubs.s8 q1, q7, q0",
            "ee.vmax.s8 q1, q1, q0",
            "ee.vld.128.ip q2, {c}, 16",
            "ee.vld.128.ip q3, {c}, 16",
            "ee.vld.128.ip q4, {c}, -32",
            "ee.vmax.s8 q5, q2, q1",
            "ee.vmin.s8 q3, q3, q5",
            "ee.vmin.s8 q2, q2, q1",
            "ee.xorq q4, q4, q0",
            "ee.vst.128.ip q2, {c}, 16",
            "ee.vst.128.ip q3, {c}, 16",
            "ee.vst.128.ip q4, {c}, 16",
            "2:",
            n = in(reg) n,
            s = inout(reg) soft.as_ptr() => _,
            m = inout(reg) message.as_ptr() => _,
            r = inout(reg) rest.as_mut_ptr() => _,
            c = inout(reg) checks.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::scatter`].
pub fn scatter(rest: &[Bytes], checks: &[Check], message: &mut [Bytes], soft: &mut [Bytes]) {
    const THREE: i8 = 3;
    let n = soft.len().min(message.len()).min(rest.len()).min(checks.len());
    // SAFETY: as in `gather`.
    unsafe {
        asm!(
            "wsr.sar {two}",
            "ee.zero.q q7",
            "ee.vldbc.8 q6, {three}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {r}, 16",
            "ee.vld.128.ip q2, {c}, 16",
            "ee.vld.128.ip q3, {c}, 16",
            "ee.vld.128.ip q4, {c}, 16",
            "ee.vsubs.s8 q1, q7, q0",
            "ee.vmax.s8 q1, q1, q0",
            // The second weakest where this bit is the weakest.
            "ee.vcmp.eq.s8 q1, q1, q2",
            "ee.xorq q3, q3, q2",
            "ee.andq q3, q3, q1",
            "ee.xorq q2, q2, q3",
            "ee.vmul.s8 q2, q2, q6",
            // Negative where the signs of the other bits say so.
            "ee.xorq q4, q4, q0",
            "ee.vcmp.lt.s8 q4, q4, q7",
            "ee.xorq q2, q2, q4",
            "ee.vsubs.s8 q2, q2, q4",
            "ee.vadds.s8 q0, q0, q2",
            "ee.vst.128.ip q2, {m}, 16",
            "ee.vst.128.ip q0, {s}, 16",
            "2:",
            two = in(reg) 2,
            three = in(reg) &THREE,
            n = in(reg) n,
            r = inout(reg) rest.as_ptr() => _,
            c = inout(reg) checks.as_ptr() => _,
            m = inout(reg) message.as_mut_ptr() => _,
            s = inout(reg) soft.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::shift`].
pub(crate) fn shift(x: &[Sample], table: &Symbol, turn: &Sample, out: &mut Symbol) {
    assert!(x.len() >= FFT_SIZE + COMPLEX);
    // SAFETY: the aligned loads start in the vector with the first sample of
    // `x` and end in the one with the last sample needed or the next, within
    // `x` as checked. `table` and `out` are whole symbols.
    unsafe {
        asm!(
            "ee.vldbc.32 q5, {turn}",
            "ee.ld.128.usar.ip q0, {x}, 16",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q1, {x}, 16",
            "wsr.sar {first}",
            "ee.vld.128.ip q3, {t}, 16",
            "ee.src.q.qup q2, q0, q1",
            "ee.cmul.s16 q4, q2, q3, 0",
            "ee.cmul.s16 q4, q2, q3, 1",
            "wsr.sar {second}",
            "ee.cmul.s16 q3, q4, q5, 0",
            "ee.cmul.s16 q3, q4, q5, 1",
            "ee.vst.128.ip q3, {o}, 16",
            "2:",
            turn = in(reg) turn,
            first = in(reg) ROOT_BITS + 1,
            second = in(reg) ROOT_BITS,
            n = in(reg) FFT_SIZE / COMPLEX,
            x = inout(reg) x.as_ptr() => _,
            t = inout(reg) table.0.as_ptr() => _,
            o = inout(reg) out.0.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::turn`].
pub fn turn(x: &Symbol, table: &Symbol, turn: &Sample, bits: [u32; 2], out: &mut Symbol) {
    // SAFETY: as many turns as a symbol has vectors.
    unsafe {
        asm!(
            "ee.vldbc.32 q5, {turn}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {t}, 16",
            "wsr.sar {first}",
            "ee.cmul.s16 q2, q0, q1, 0",
            "ee.cmul.s16 q2, q0, q1, 1",
            "wsr.sar {second}",
            "ee.cmul.s16 q3, q2, q5, 0",
            "ee.cmul.s16 q3, q2, q5, 1",
            "ee.vst.128.ip q3, {o}, 16",
            "2:",
            turn = in(reg) turn,
            first = in(reg) bits[0],
            second = in(reg) bits[1],
            n = in(reg) FFT_SIZE / COMPLEX,
            x = inout(reg) x.0.as_ptr() => _,
            t = inout(reg) table.0.as_ptr() => _,
            o = inout(reg) out.0.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::add_turned`].
pub fn add_turned(x: &Symbol, turn: &Sample, out: &mut [Lanes]) {
    // SAFETY: as many turns as the shorter of the two has vectors.
    unsafe {
        asm!(
            "ee.vldbc.32 q5, {turn}",
            "wsr.sar {bits}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {o}, 0",
            "ee.cmul.s16 q2, q0, q5, 0",
            "ee.cmul.s16 q2, q0, q5, 1",
            "ee.vadds.s16 q1, q1, q2",
            "ee.vst.128.ip q1, {o}, 16",
            "2:",
            turn = in(reg) turn,
            bits = in(reg) 15,
            n = in(reg) out.len().min(FFT_SIZE / COMPLEX),
            x = inout(reg) x.0.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::signed`].
pub fn signed(signs: &[u8], size: i16, out: &mut [Lanes]) {
    static BITS: Lanes = Lanes([1, 2, 4, 8, 16, 32, 64, 128]);
    let sizes = [size, size ^ -size];
    // SAFETY: as many turns as the shorter slice has elements; a byte and a
    // vector each.
    unsafe {
        asm!(
            "ee.vld.128.ip q6, {b}, 0",
            "ee.vldbc.16.ip q5, {z}, 2",
            "ee.vldbc.16.ip q7, {z}, 0",
            "loopnez {n}, 2f",
            // The byte into all lanes; its double in the upper half of each
            // lane does not matter.
            "ee.vldbc.8.ip q0, {s}, 1",
            "nop",
            "ee.andq q0, q0, q6",
            "ee.vcmp.eq.s16 q0, q0, q6",
            "ee.andq q0, q0, q7",
            "ee.xorq q0, q0, q5",
            "ee.vst.128.ip q0, {o}, 16",
            "2:",
            b = inout(reg) &raw const BITS => _,
            z = inout(reg) sizes.as_ptr() => _,
            n = in(reg) signs.len().min(out.len()),
            s = inout(reg) signs.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::add_shifted`].
pub fn add_shifted(sum: &mut [u32], ring: &[u32], bits: u32) {
    assert!(ring.len() > sum.len() && bits < 32);
    // SAFETY: each turn reads the next word of `ring`, one ahead, and changes
    // one of `sum`.
    unsafe {
        asm!(
            "ssr {bits}",
            "l32i {a}, {r}, 0",
            "loopnez {n}, 2f",
            "l32i {b}, {r}, 4",
            "l32i {x}, {s}, 0",
            "addi {r}, {r}, 4",
            "src {a}, {b}, {a}",
            "xor {x}, {x}, {a}",
            "s32i {x}, {s}, 0",
            "mov {a}, {b}",
            "addi {s}, {s}, 4",
            "2:",
            bits = in(reg) bits,
            n = in(reg) sum.len(),
            r = inout(reg) ring.as_ptr() => _,
            s = inout(reg) sum.as_mut_ptr() => _,
            a = out(reg) _,
            b = out(reg) _,
            x = out(reg) _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::swap`].
pub fn swap(x: &mut Symbol) {
    // SAFETY: each turn reads and writes two vectors of the symbol.
    unsafe {
        asm!(
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {x}, -16",
            "ee.vunzip.16 q0, q1",
            "ee.vzip.16 q1, q0",
            "ee.vst.128.ip q1, {x}, 16",
            "ee.vst.128.ip q0, {x}, 16",
            "2:",
            n = in(reg) FFT_SIZE / COMPLEX / 2,
            x = inout(reg) x.0.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::reorder`].
pub(crate) fn reorder(x: &Symbol, order: &Order, out: &mut Symbol) {
    // Four neighbours go to four quarters of the output, and what was a quarter
    // apart comes together: sixteen samples at once are a square that changes
    // rows for columns.
    //
    // SAFETY: 32 turns read four vectors, 512 bytes apart, from each of the
    // first 32 places, so all of `x`. The table holds each of the 32 offsets
    // into the first quarter of `out` once.
    unsafe {
        asm!(
            "loopnez {n}, 2f",
            "l16ui {o}, {t}, 0",
            "ee.vld.128.xp q0, {x}, {step}",
            "ee.vld.128.xp q1, {x}, {step}",
            "ee.vld.128.xp q2, {x}, {step}",
            "ee.vld.128.xp q3, {x}, {back}",
            "add {o}, {o}, {out}",
            "ee.vzip.32 q0, q1",
            "ee.vzip.32 q2, q3",
            "ee.vzip.32 q0, q2",
            "ee.vzip.32 q1, q3",
            "addi {t}, {t}, 2",
            "ee.vst.128.xp q0, {o}, {step}",
            "ee.vst.128.xp q1, {o}, {step}",
            "ee.vst.128.xp q2, {o}, {step}",
            "ee.vst.128.ip q3, {o}, 0",
            "2:",
            n = in(reg) FFT_SIZE / 16,
            x = inout(reg) x.0.as_ptr() => _,
            t = inout(reg) order.0.as_ptr() => _,
            out = in(reg) out.0.as_mut_ptr(),
            o = out(reg) _,
            step = in(reg) 512,
            back = in(reg) 16 - 3 * 512,
            options(nostack),
        );
    }
}

/// See [`super::portable::copy`].
pub fn copy(from: &[Lanes], to: &mut [Lanes]) {
    // SAFETY: as many turns as the shorter slice has vectors.
    unsafe {
        asm!(
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {f}, 16",
            "ee.vst.128.ip q0, {t}, 16",
            "2:",
            n = in(reg) from.len().min(to.len()),
            f = inout(reg) from.as_ptr() => _,
            t = inout(reg) to.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::unsign`].
pub fn unsign(y: &mut [Lanes], signs: &[u8]) {
    static BITS: [Lanes; 2] = [Lanes([1, 2, 4, 8, 16, 32, 64, 128]), Lanes([1; LANES])];
    // SAFETY: as many turns as the shorter slice has elements; a vector and a
    // byte each.
    unsafe {
        asm!(
            "ee.vld.128.ip q6, {b}, 16",
            "ee.vld.128.ip q7, {b}, 0",
            "wsr.sar {one}",
            "loopnez {n}, 2f",
            // The byte into all lanes; its double in the upper half of each
            // lane does not matter.
            "ee.vldbc.8.ip q1, {s}, 1",
            "ee.vld.128.ip q0, {y}, 0",
            "ee.andq q1, q1, q6",
            "ee.vcmp.eq.s16 q1, q1, q6",
            // -1 where the bit is 1, or else 1.
            "ee.orq q1, q1, q7",
            "ee.cmul.s16 q2, q1, q0, 2",
            "ee.cmul.s16 q2, q1, q0, 3",
            "ee.vst.128.ip q2, {y}, 16",
            "2:",
            b = inout(reg) BITS.as_ptr() => _,
            one = in(reg) 1,
            n = in(reg) y.len().min(signs.len()),
            y = inout(reg) y.as_mut_ptr() => _,
            s = inout(reg) signs.as_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::demap`].
pub fn demap(y: &[Lanes], h: &[Lanes], shift: u32, out: &mut [Bytes]) {
    const LIMITS: [i16; 2] = [127, -127];
    let n = out.len().min(y.len() / 2).min(h.len() / 2);
    // SAFETY: `n` turns of 32, 32 and 16 bytes stay within the slices, which
    // their types align.
    unsafe {
        asm!(
            "wsr.sar {shift}",
            "ee.vldbc.16.ip q6, {l}, 2",
            "ee.vldbc.16 q7, {l}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {y}, 16",
            "ee.vld.128.ip q1, {h}, 16",
            "ee.vld.128.ip q2, {y}, 16",
            "ee.vld.128.ip q3, {h}, 16",
            // Parts 2 and 3 take the conjugate of the first factor.
            "ee.cmul.s16 q4, q1, q0, 2",
            "ee.cmul.s16 q4, q1, q0, 3",
            "ee.cmul.s16 q5, q3, q2, 2",
            "ee.cmul.s16 q5, q3, q2, 3",
            "ee.vmin.s16 q4, q4, q6",
            "ee.vmin.s16 q5, q5, q6",
            "ee.vmax.s16 q4, q4, q7",
            "ee.vmax.s16 q5, q5, q7",
            "ee.vunzip.8 q4, q5",
            "ee.vst.128.ip q4, {o}, 16",
            "2:",
            shift = in(reg) shift,
            l = inout(reg) LIMITS.as_ptr() => _,
            n = in(reg) n,
            y = inout(reg) y.as_ptr() => _,
            h = inout(reg) h.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::power`].
pub fn power(x: &[Bytes]) -> u32 {
    let sum: u32;
    // SAFETY: as many turns of 16 bytes as there are vectors.
    unsafe {
        asm!(
            "ee.zero.accx",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vmulas.s8.accx q0, q0",
            "2:",
            "movi.n {t}, 0",
            "ee.srs.accx {sum}, {t}, 0",
            n = in(reg) x.len(),
            x = inout(reg) x.as_ptr() => _,
            t = out(reg) _,
            sum = lateout(reg) sum,
            options(nostack, readonly),
        );
    }
    sum
}

/// See [`super::portable::weigh`].
pub fn weigh(x: &mut [Bytes], weight: i8) {
    // SAFETY: as above.
    unsafe {
        asm!(
            "movi.n {t}, 6",
            "wsr.sar {t}",
            "ee.vldbc.8 q1, {w}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 0",
            "ee.vmul.s8 q0, q0, q1",
            "ee.vst.128.ip q0, {x}, 16",
            "2:",
            w = in(reg) &weight,
            n = in(reg) x.len(),
            x = inout(reg) x.as_mut_ptr() => _,
            t = out(reg) _,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::flip`].
pub fn flip(x: &mut [Bytes], signs: &[[u8; 2]]) {
    static BITS: Bytes = Bytes([1, 2, 4, 8, 16, 32, 64, -128, 1, 2, 4, 8, 16, 32, 64, -128]);
    let n = x.len().min(signs.len());
    // SAFETY: `n` turns of 16 and 2 bytes stay within the slices.
    unsafe {
        asm!(
            "ee.vld.128.ip q6, {b}, 0",
            "ee.zero.q q7",
            "loopnez {n}, 2f",
            // Each of the two bytes into eight lanes.
            "ee.vldbc.8.ip q1, {s}, 1",
            "ee.vldbc.8.ip q2, {s}, 1",
            "ee.vunzip.8 q1, q2",
            "ee.vld.128.ip q0, {x}, 0",
            "ee.andq q1, q1, q6",
            "ee.vcmp.eq.s8 q1, q1, q6",
            "ee.vsubs.s8 q3, q7, q0",
            // Choose by the mask: x ^ ((x ^ -x) & mask).
            "ee.xorq q3, q3, q0",
            "ee.andq q3, q3, q1",
            "ee.xorq q0, q0, q3",
            "ee.vst.128.ip q0, {x}, 16",
            "2:",
            b = in(reg) &BITS,
            n = in(reg) n,
            x = inout(reg) x.as_mut_ptr() => _,
            s = inout(reg) signs.as_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::split`].
pub fn split(x: &[Bytes], first: &mut [Bytes], second: &mut [Bytes]) {
    let n = (x.len() / 2).min(first.len()).min(second.len());
    // SAFETY: `n` turns of 32, 16 and 16 bytes stay within the slices.
    unsafe {
        asm!(
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {x}, 16",
            "ee.vunzip.8 q0, q1",
            "ee.vst.128.ip q0, {a}, 16",
            "ee.vst.128.ip q1, {b}, 16",
            "2:",
            n = in(reg) n,
            x = inout(reg) x.as_ptr() => _,
            a = inout(reg) first.as_mut_ptr() => _,
            b = inout(reg) second.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::rotate`].
pub fn rotate(from: &[Bytes], z: usize, shift: usize, to: &mut [Bytes]) {
    assert!(z >= 16 && shift < z && 16 * from.len() >= z + 32 && 16 * to.len() < z + 16);
    let start = from.as_ptr().cast::<u8>();
    // Vectors up to the end of the ring, and the place in it to go on from.
    let before = (z - shift).div_ceil(16).min(to.len());
    let rest = shift + 16 * before - z.min(shift + 16 * before);
    let mut to_ptr = to.as_mut_ptr();
    for (at, n) in [(shift, before), (rest, to.len() - before)] {
        if n == 0 {
            continue;
        }
        // SAFETY: the `n` vectors from `at` end at most 15 values after the
        // ring. The aligned loads read the vectors that hold these and, if
        // `at` is aligned, one more. All are within the 32 values after the
        // ring that were checked for. `to` is written from start to end.
        unsafe {
            asm!(
                "ee.ld.128.usar.ip q0, {f}, 16",
                "loopnez {n}, 2f",
                "ee.vld.128.ip q1, {f}, 16",
                "ee.src.q.qup q2, q0, q1",
                "ee.vst.128.ip q2, {t}, 16",
                "2:",
                f = inout(reg) start.add(at) => _,
                n = in(reg) n,
                t = inout(reg) to_ptr,
                options(nostack),
            );
        }
    }
}

/// See [`super::portable::resample`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn resample(input: &[Sample], out: &mut [Sample], phases: &[Phase; 12], bias: &Bias) {
    if out.is_empty() {
        return;
    }
    assert!(input.len() >= (out.len() - 1) * 25 / 12 + 8);
    for (i, out) in out.chunks_mut(12).enumerate() {
        // SAFETY: turn `n` loads the aligned vectors that hold the 8 samples
        // from `n * 25 / 12` on, which are within `input` as checked above. If
        // they start on a vector, the third one loaded lies behind them; where
        // that is not within `input` it is still within the next 16 bytes of
        // memory, and not used. The taps are 4 vectors for each turn, of which
        // there are at most 12.
        unsafe {
            asm!(
                "loopnez {n}, 2f",
                "mov {p}, {x}",
                "ee.ld.128.usar.ip q0, {p}, 16",
                "ee.vld.128.ip q1, {p}, 16",
                "ee.vld.128.ip q6, {t}, 16",
                "ee.ld.accx.ip {b}, 8",
                "ee.src.q.ld.ip q3, {p}, 16, q0, q1",
                "ee.vmulas.s16.accx.ld.ip q6, {t}, 16, q0, q6",
                "ee.src.q q1, q1, q3",
                "addi {x}, {x}, 8",
                "ee.vmulas.s16.accx.ld.ip q6, {t}, 16, q1, q6",
                "ee.srs.accx {re}, {shift}, 0",
                "ee.ld.accx.ip {b}, -8",
                "ee.vmulas.s16.accx.ld.ip q6, {t}, 16, q0, q6",
                "clamps {re}, {re}, 15",
                "ee.vmulas.s16.accx q1, q6",
                "s16i {re}, {o}, 0",
                "ee.srs.accx {im}, {shift}, 0",
                "clamps {im}, {im}, 15",
                "s16i {im}, {o}, 2",
                "addi {o}, {o}, 4",
                "2:",
                n = in(reg) out.len(),
                x = inout(reg) input.as_ptr().add(25 * i) => _,
                t = inout(reg) phases.as_ptr() => _,
                o = inout(reg) out.as_mut_ptr() => _,
                b = inout(reg) bias.0.as_ptr() => _,
                shift = in(reg) 15,
                p = out(reg) _,
                re = out(reg) _,
                im = out(reg) _,
                options(nostack),
            );
        }
    }
}

/// See [`super::portable::zero`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn zero(x: &mut [Lanes]) {
    // SAFETY: `x.len()` turns of 16 bytes stay within `x`, which is aligned.
    unsafe {
        asm!(
            "ee.zero.q q0",
            "loopnez {n}, 2f",
            "ee.vst.128.ip q0, {x}, 16",
            "2:",
            n = in(reg) x.len(),
            x = inout(reg) x.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::loudest`].
pub fn loudest(x: &[Lanes]) -> u16 {
    let mut n = x.len();
    // SAFETY: `n` turns of 16 bytes stay within `x`, which is aligned.
    unsafe {
        asm!(
            "ee.zero.q q6",
            "ee.zero.q q7",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vmax.s16 q6, q6, q0",
            "ee.vmin.s16 q7, q7, q0",
            "2:",
            // As in [`peak`].
            "ee.zero.q q0",
            "ee.vsubs.s16 q7, q0, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.orq q7, q6, q6",
            "ee.vunzip.16 q6, q7",
            "ee.vmax.s16 q6, q6, q7",
            "ee.movi.32.a q6, {n}, 0",
            "extui {n}, {n}, 0, 16",
            x = inout(reg) x.as_ptr() => _,
            n = inout(reg) n,
            options(nostack, readonly),
        );
    }
    n as u16
}

/// See [`super::portable::narrow`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn narrow(x: &mut [Lanes], scale: i16, limit: i16) {
    assert!(x.len() % 2 == 0 && (0..128).contains(&limit));
    let limits = [limit, -limit];
    // SAFETY: half as many turns as vectors read two of them and write one, to
    // where what has been read before was. `x` is aligned.
    unsafe {
        asm!(
            "wsr.sar {t}",
            "ee.vldbc.16 q2, {s}",
            "ee.vldbc.16 q3, {l}",
            "addi {l}, {l}, 2",
            "ee.vldbc.16 q4, {l}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.vld.128.ip q1, {x}, 16",
            "ee.vmul.s16 q0, q0, q2",
            "ee.vmul.s16 q1, q1, q2",
            "ee.vmin.s16 q0, q0, q3",
            "ee.vmin.s16 q1, q1, q3",
            "ee.vmax.s16 q0, q0, q4",
            "ee.vmax.s16 q1, q1, q4",
            "ee.vunzip.8 q0, q1",
            "ee.vst.128.ip q0, {o}, 16",
            "2:",
            s = in(reg) &scale,
            l = inout(reg) limits.as_ptr() => _,
            n = in(reg) x.len() / 2,
            x = inout(reg) x.as_ptr() => _,
            o = inout(reg) x.as_mut_ptr() => _,
            t = in(reg) 15,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::widen`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn widen(x: &mut [Lanes]) {
    assert!(x.len() % 2 == 0);
    let half = x.len() / 2;
    // SAFETY: half as many turns as vectors read one from the second half
    // and write two, the second of them no further than what was read. `x` is
    // aligned.
    unsafe {
        asm!(
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 16",
            "ee.zero.q q1",
            // Each byte becomes the high one of a value.
            "ee.vzip.8 q1, q0",
            "ee.vst.128.ip q1, {o}, 16",
            "ee.vst.128.ip q0, {o}, 16",
            "2:",
            n = in(reg) half,
            x = inout(reg) x.as_ptr().add(half) => _,
            o = inout(reg) x.as_mut_ptr() => _,
            options(nostack),
        );
    }
}

/// See [`super::portable::amplify`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn amplify(x: &mut [Lanes], gain: i16) {
    // SAFETY: `x.len()` turns of 16 bytes stay within `x`, which is aligned.
    unsafe {
        asm!(
            "wsr.sar {t}",
            "ee.vldbc.16 q1, {g}",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {x}, 0",
            "nop",
            "ee.vmul.s16 q0, q0, q1",
            "nop",
            "ee.vst.128.ip q0, {x}, 16",
            "2:",
            g = in(reg) &gain,
            n = in(reg) x.len(),
            x = inout(reg) x.as_mut_ptr() => _,
            t = in(reg) 10,
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::upsample`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn upsample(input: &[Sample], phases: &[upsample::Phase], out: &mut [[u32; 4]]) {
    assert!(phases.len() == out.len() && out.as_ptr().addr() % 16 == 0);
    let [first, ..] = phases else { return };
    let steps = phases[phases.len() - 1].step[1] - first.step[1];
    assert!(input.len() >= steps as usize + REACH);
    debug_assert_eq!(steps, phases[1..].iter().zip(phases).map(|(_, p)| p.step[0] / 4 + REACH as i32 - 1).sum::<i32>());
    // SAFETY: turn `n` uses the 7 samples of group `n`, which are within
    // `input` as checked above, and the 7 vectors of its taps; the step is in
    // the first word of the one after them. The first two of both for the next
    // group are loaded at the end of a turn, as a vector can only be used two
    // instructions after it was loaded without waiting. After the last turn
    // those are up to 32 bytes past the end: still memory, and not used. `out`
    // is aligned.
    unsafe {
        asm!(
            "wsr.sar {six}",
            "ee.vld.128.ip q0, {t}, 16",
            "ee.vldbc.32.ip q1, {x}, 4",
            "ee.vld.128.ip q4, {t}, 16",
            "ee.vldbc.32.ip q2, {x}, 4",
            "ee.zero.qacc",
            "loopnez {n}, 2f",
            "ee.vmulas.s16.qacc.ld.ip q5, {t}, 16, q0, q1",
            "ee.vldbc.32.ip q3, {x}, 4",
            "ee.vmulas.s16.qacc.ld.ip q0, {t}, 16, q4, q2",
            "l32i {step}, {t}, 48",
            "ee.vldbc.32.ip q1, {x}, 4",
            "ee.vmulas.s16.qacc.ld.ip q4, {t}, 16, q5, q3",
            "ee.vldbc.32.ip q2, {x}, 4",
            "ee.vmulas.s16.qacc.ld.ip q5, {t}, 16, q0, q1",
            "ee.vldbc.32.ip q3, {x}, 4",
            "ee.vmulas.s16.qacc.ld.ip q0, {t}, 32, q4, q2",
            "ee.vldbc.32.xp q1, {x}, {step}",
            "ee.vmulas.s16.qacc q5, q3",
            "nop",
            "ee.vmulas.s16.qacc q0, q1",
            "ee.vld.128.ip q0, {t}, 16",
            "ee.vldbc.32.ip q1, {x}, 4",
            "ee.srcmb.s16.qacc q7, {shift}, 0",
            "ee.zero.qacc",
            "ee.vld.128.ip q4, {t}, 16",
            "ee.vsr.32 q7, q7",
            "ee.vldbc.32.ip q2, {x}, 4",
            "ee.vst.128.ip q7, {o}, 16",
            "2:",
            six = in(reg) 6,
            shift = in(reg) 14,
            step = out(reg) _,
            x = inout(reg) input.as_ptr() => _,
            t = inout(reg) phases.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            n = in(reg) out.len(),
            out("sar") _,
            options(nostack),
        );
    }
}

/// See [`super::portable::unpack`].
#[unsafe(link_section = ".rwtext.nrwave")]
#[inline(never)]
pub fn unpack(words: &[[u32; 4]], out: &mut [Lanes]) {
    assert!(words.len() == out.len() && words.as_ptr().addr() % 16 == 0);
    // Shifts the lower group to the top of its half, and then by multiplying
    // the upper one, with what is above it going over the edge.
    let factors = Lanes([1 << 6, 1 << 12, 1 << 6, 1 << 12, 1 << 6, 1 << 12, 1 << 6, 1 << 12]);
    // SAFETY: `out.len()` turns of 16 bytes stay within both slices, which are
    // aligned.
    unsafe {
        asm!(
            "wsr.sar {six}",
            "ee.vld.128.ip q7, {f}, 0",
            "loopnez {n}, 2f",
            "ee.vld.128.ip q0, {w}, 16",
            "nop",
            "ee.vsl.32 q1, q0",
            "ee.vmul.s16 q2, q1, q7",
            "nop",
            "ee.vst.128.ip q2, {o}, 16",
            "2:",
            six = in(reg) 6,
            f = inout(reg) factors.0.as_ptr() => _,
            n = in(reg) out.len(),
            w = inout(reg) words.as_ptr() => _,
            o = inout(reg) out.as_mut_ptr() => _,
            out("sar") _,
            options(nostack),
        );
    }
}
