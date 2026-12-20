//! The innermost loops. Each exists in plain Rust, which defines the result,
//! and in the vector instructions of the ESP32-S3 as inline assembly. Some
//! also exist as Rust that compiles to the same instructions. All give the
//! same result to the bit. The assembly is used, as it is faster; the others
//! are there to check it.

/// Plain Rust.
pub mod portable;

/// Inline assembly.
#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
#[allow(unsafe_code)]
pub mod assembly;
/// Rust on top of [`vector`].
#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
pub mod compiled;
#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
#[allow(unsafe_code)]
pub mod vector;

#[cfg(all(feature = "esp32s3", target_arch = "xtensa"))]
pub use assembly::*;
#[cfg(not(all(feature = "esp32s3", target_arch = "xtensa")))]
pub use portable::*;

/// Size of the largest real or imaginary part in a symbol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peak(pub u16);

/// Values worked on at once. The polar loops take whole multiples of it.
pub const LANES: usize = 8;

/// Eight values, aligned for vector units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Lanes(pub [i16; LANES]);

/// Sixteen small values, aligned for vector units. The LDPC loops work on
/// these.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Bytes(pub [i8; 16]);

impl Bytes {
    /// All zero.
    pub const ZERO: Self = Self([0; 16]);
}

/// What one LDPC check knows about the bits it covers, for 16 checks at once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct Check {
    /// Weakest of its bits.
    pub first: Bytes,
    /// Second weakest.
    pub second: Bytes,
    /// Product of the signs, in the top bit.
    pub sign: Bytes,
}

impl Check {
    /// Before any bit has been seen.
    pub const START: Self =
        Self { first: Bytes([i8::MAX; 16]), second: Bytes([i8::MAX; 16]), sign: Bytes::ZERO };
}

/// The values of a slice in a row.
#[allow(unsafe_code)]
pub fn flat(x: &[Bytes]) -> &[i8] {
    // SAFETY: `Bytes` is 16 bytes without padding.
    unsafe { core::slice::from_raw_parts(x.as_ptr().cast(), 16 * x.len()) }
}

/// The values of a slice in a row.
#[allow(unsafe_code)]
pub fn flat_mut(x: &mut [Bytes]) -> &mut [i8] {
    // SAFETY: as in [`flat`].
    unsafe { core::slice::from_raw_parts_mut(x.as_mut_ptr().cast(), 16 * x.len()) }
}
