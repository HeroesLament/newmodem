//! The vector unit of the ESP32-S3, as Rust values.
//!
//! The compiler knows every instruction of the unit but does not hand out its
//! registers: whoever uses an instruction names them. Here each register is a
//! value of its own type, so that the borrow checker keeps track of them.
//! Every method compiles to the one instruction it stands for.
//!
//! What this costs over assembly: loads and stores move their pointer along
//! for free, but the compiler's intrinsics drop the new value, so it computes
//! each address itself.

use core::arch::asm;

use super::super::fft::{Roots, Symbol};
use super::super::FFT_SIZE;
use super::{Lanes, LANES};

extern "unadjusted" {
    #[link_name = "llvm.xtensa.ee.vld.128.ip"]
    fn vld_128_ip(q: i32, from: i32, step: i32);
    #[link_name = "llvm.xtensa.ee.vst.128.ip"]
    fn vst_128_ip(q: i32, to: i32, step: i32);
    #[link_name = "llvm.xtensa.ee.vldbc.16"]
    fn vldbc_16(q: i32, from: i32);
    #[link_name = "llvm.xtensa.ee.zero.q"]
    fn zero_q(q: i32);
    #[link_name = "llvm.xtensa.ee.vadds.s16"]
    fn vadds_s16(z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.vsubs.s16"]
    fn vsubs_s16(z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.vmul.s16"]
    fn vmul_s16(z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.cmul.s16"]
    fn cmul_s16(z: i32, x: i32, y: i32, part: i32);
    #[link_name = "llvm.xtensa.ee.vmax.s16"]
    fn vmax_s16(z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.vmin.s16"]
    fn vmin_s16(z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.vmax.s16.st.incp"]
    fn vmax_s16_st_incp(stored: i32, to: i32, z: i32, x: i32, y: i32);
    #[link_name = "llvm.xtensa.ee.vunzip.32"]
    fn vunzip_32(a: i32, b: i32);
}

/// Vector register number `N`.
pub struct Q<const N: i32>(());

/// All eight registers.
#[allow(missing_docs)]
pub struct Registers {
    pub q0: Q<0>,
    pub q1: Q<1>,
    pub q2: Q<2>,
    pub q3: Q<3>,
    pub q4: Q<4>,
    pub q5: Q<5>,
    pub q6: Q<6>,
    pub q7: Q<7>,
}

impl Registers {
    /// Takes the registers for one loop, with products shifted right by
    /// `shift`.
    ///
    /// The shift amount is a register the compiler uses as well, for shifts
    /// by a variable amount. None may come between this and the last
    /// multiplication; the comparison with plain Rust on the chip would show
    /// it.
    #[inline(always)]
    pub(super) fn take(shift: u32) -> Self {
        // SAFETY: the compiler never uses the vector registers by itself, and
        // no loop here calls another. The shift register is declared.
        unsafe { asm!("wsr.sar {0}", in(reg) shift, out("sar") _, options(nomem, nostack)) };
        Self { q0: Q(()), q1: Q(()), q2: Q(()), q3: Q(()), q4: Q(()), q5: Q(()), q6: Q(()), q7: Q(()) }
    }
}

// SAFETY, for all of these: an instruction only touches the registers it
// names, which the caller holds, and memory it was given a reference to, whose
// type has the right size and alignment.
#[allow(missing_docs)]
impl<const Z: i32> Q<Z> {
    #[inline(always)]
    pub fn load(&mut self, from: &Lanes) {
        unsafe { vld_128_ip(Z, core::ptr::from_ref(from) as i32, 0) }
    }

    #[inline(always)]
    pub fn store(&self, to: &mut Lanes) {
        unsafe { vst_128_ip(Z, core::ptr::from_mut(to) as i32, 0) }
    }

    #[inline(always)]
    pub fn zero(&mut self) {
        unsafe { zero_q(Z) }
    }

    /// The same value in all lanes.
    #[inline(always)]
    pub fn broadcast(&mut self, value: &i16) {
        unsafe { vldbc_16(Z, core::ptr::from_ref(value) as i32) }
    }

    #[inline(always)]
    pub fn add<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe { vadds_s16(Z, X, Y) }
    }

    #[inline(always)]
    pub fn add_to<const Y: i32>(&mut self, _y: &Q<Y>) {
        unsafe { vadds_s16(Z, Z, Y) }
    }

    #[inline(always)]
    pub fn sub<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe { vsubs_s16(Z, X, Y) }
    }

    /// Replaces this by `x` minus it.
    #[inline(always)]
    pub fn sub_from<const X: i32>(&mut self, _x: &Q<X>) {
        unsafe { vsubs_s16(Z, X, Z) }
    }

    /// The lower 16 bits of the shifted product.
    #[inline(always)]
    pub fn mul<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe { vmul_s16(Z, X, Y) }
    }

    #[inline(always)]
    pub fn mul_by<const Y: i32>(&mut self, _y: &Q<Y>) {
        unsafe { vmul_s16(Z, Z, Y) }
    }

    /// Four complex products, which take two instructions.
    #[inline(always)]
    pub fn mul_complex<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe {
            cmul_s16(Z, X, Y, 0);
            cmul_s16(Z, X, Y, 1);
        }
    }

    #[inline(always)]
    pub fn max<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe { vmax_s16(Z, X, Y) }
    }

    #[inline(always)]
    pub fn max_with<const Y: i32>(&mut self, _y: &Q<Y>) {
        unsafe { vmax_s16(Z, Z, Y) }
    }

    /// [`max_with`](Self::max_with), and in the same instruction writes the
    /// other register to memory.
    #[inline(always)]
    pub fn max_with_stored<const Y: i32>(&mut self, _y: &Q<Y>, to: &mut Lanes) {
        unsafe { vmax_s16_st_incp(Y, core::ptr::from_mut(to) as i32, Z, Z, Y) }
    }

    #[inline(always)]
    pub fn min<const X: i32, const Y: i32>(&mut self, _x: &Q<X>, _y: &Q<Y>) {
        unsafe { vmin_s16(Z, X, Y) }
    }

    #[inline(always)]
    pub fn min_with<const Y: i32>(&mut self, _y: &Q<Y>) {
        unsafe { vmin_s16(Z, Z, Y) }
    }

    /// From pairs of samples spread over both registers: the first ones here,
    /// the second ones in the other.
    #[inline(always)]
    pub fn unzip<const Y: i32>(&mut self, _other: &mut Q<Y>) {
        unsafe { vunzip_32(Z, Y) }
    }
}

/// Vectors in a symbol.
pub(super) const VECTORS: usize = 2 * FFT_SIZE / LANES;

impl Symbol {
    /// The symbol as vectors of four samples.
    pub(super) fn lanes(&self) -> &[Lanes; VECTORS] {
        // SAFETY: both are 1024 `i16` in a row, aligned to 16 bytes.
        unsafe { &*core::ptr::from_ref(self).cast() }
    }

    pub(super) fn lanes_mut(&mut self) -> &mut [Lanes; VECTORS] {
        // SAFETY: as above.
        unsafe { &mut *core::ptr::from_mut(self).cast() }
    }
}

impl Roots {
    pub(super) fn lanes(&self) -> &[Lanes; VECTORS / 2] {
        // SAFETY: both are 512 `i16` in a row, aligned to 16 bytes.
        unsafe { &*core::ptr::from_ref(self).cast() }
    }
}
