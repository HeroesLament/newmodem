use core::arch::asm;
use core::fmt::Write;

use super::{cycle_count, Usb};

/// Cycles that a few instructions take, as the mean of 800 copies.
macro_rules! pairs {
    ($($name:literal: $($line:literal)+;)+) => {
        &[$(($name, [$($line),+].len() as u32, || {
            let mut memory = [super::Lanes([1; 8]); 4];
            let start = cycle_count();
            // SAFETY: the pointer stays within `memory` or comes back to it
            // before it is used, and only vector registers change.
            unsafe {
                asm!(
                    "loopnez {n}, 2f",
                    ".rept 8",
                    $($line,)+
                    ".endr",
                    "2:",
                    "/* {p} {t} {f} */",
                    n = in(reg) 100,
                    p = inout(reg) memory.as_mut_ptr() => _,
                    t = out(reg) _,
                    f = in(reg) 4,
                    out("sar") _,
                );
            }
            cycle_count().wrapping_sub(start)
        })),+]
    };
}

type Pair = (&'static str, u32, fn() -> u32);

pub fn run(_: u32) {
    let pairs: &[Pair] = pairs! {
        "nop": "nop";
        "vld, then its use": "ee.vld.128.ip q0, {p}, 0" "ee.vadds.s16 q1, q0, q0";
        "vld, other, then its use": "ee.vld.128.ip q0, {p}, 0" "ee.vadds.s16 q3, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "vadds, then its use": "ee.vadds.s16 q0, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "vmul, then its use": "ee.vmul.s16 q0, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "vmul, other, then its use": "ee.vmul.s16 q0, q2, q2" "ee.vadds.s16 q3, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "cmul 0, cmul 1 into one": "ee.cmul.s16 q0, q2, q3, 0" "ee.cmul.s16 q0, q2, q3, 1";
        "cmul 1, then its use": "ee.cmul.s16 q0, q2, q3, 1" "ee.vadds.s16 q1, q0, q0";
        "cmul 1, other, then its use": "ee.cmul.s16 q0, q2, q3, 1" "ee.vadds.s16 q4, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "vunzip, then its use": "ee.vunzip.32 q0, q1" "ee.vadds.s16 q2, q0, q0";
        "vmax, then its use": "ee.vmax.s16 q0, q2, q2" "ee.vadds.s16 q1, q0, q0";
        "vmax.st of fresh vadds": "ee.vadds.s16 q0, q2, q2" "ee.vmax.s16.st.incp q0, {p}, q4, q4, q0" "addi {p}, {p}, -16";
        "vmax.st of old value": "ee.vadds.s16 q1, q2, q2" "ee.vmax.s16.st.incp q0, {p}, q4, q4, q0" "addi {p}, {p}, -16";
        "vst of fresh vadds": "ee.vadds.s16 q0, q2, q2" "ee.vst.128.ip q0, {p}, 0";
        "vst of old value": "ee.vadds.s16 q1, q2, q2" "ee.vst.128.ip q0, {p}, 0";
        "vld after vst": "ee.vst.128.ip q0, {p}, 0" "ee.vld.128.ip q1, {p}, 0";
        "two vld in a row": "ee.vld.128.ip q0, {p}, 0" "ee.vld.128.ip q1, {p}, 0";
        "vld with pointer just moved": "addi {p}, {p}, 0" "ee.vld.128.ip q0, {p}, 0";
        "vld.ip twice on one pointer": "ee.vld.128.ip q0, {p}, 16" "ee.vld.128.ip q1, {p}, -16";
        "src.q.qup, then its use": "ee.src.q.qup q0, q2, q3" "ee.vadds.s16 q1, q0, q0";
        "vmul.ld.incp": "ee.vmul.s16.ld.incp q0, {p}, q1, q2, q3" "addi {p}, {p}, -16";
        "cmul.ld.incp": "ee.cmul.s16.ld.incp q0, {p}, q1, q2, q3, 0" "addi {p}, {p}, -16";
        "wsr.sar, then cmul": "wsr.sar {f}" "ee.cmul.s16 q0, q2, q3, 0";
        "l32i, then its use": "l32i {t}, {p}, 0" "addi {t}, {t}, 1";
        "l16ui, other, then its use": "l16ui {t}, {p}, 0" "nop" "addi {t}, {t}, 1";
        "mull, then its use": "mull {t}, {f}, {f}" "addi {t}, {t}, 1";
    };
    for (name, instructions, f) in pairs {
        f();
        let cycles = f();
        let _ = writeln!(Usb, "  {name}: {}.{:02} cycles for {instructions}\r", cycles / 800, cycles % 800 / 8);
    }
}
