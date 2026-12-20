//! 5G NR for a small phone (UE).
//!
//! The library is `no_std`, does not allocate and has no dependencies, so the
//! same code runs on a PC against a simulated base station and on an ESP32-S3.
//! The host supplies a [`radio::Radio`]. From the top down:
//!
//! - [`phone`] is the way in: from switching on to sending packets.
//! - [`ue`] is what it is made of: what to receive and send when.
//! - [`stack`] holds the protocols: MAC, RLC, PDCP, RRC and NAS.
//! - [`phy`] holds the waveforms and codes. Each channel can be used alone.
//! - [`crypto`] holds what the protocols need of it.
//!
//! What works, and what does not, is in `ARE_WE_5G_YET.md`. In short: one
//! known 5 MHz cell at 15 kHz spacing, one antenna, QPSK. Samples are 16-bit
//! integers and nothing uses floating point at run time.
#![cfg_attr(not(any(test, feature = "std")), no_std)]
#![cfg_attr(
    all(feature = "esp32s3", target_arch = "xtensa"),
    feature(asm_experimental_arch, link_llvm_intrinsics, abi_unadjusted)
)]
#![cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(internal_features))]
#![deny(unsafe_code)]
#![warn(missing_docs)]

pub mod crypto;
pub mod phone;
pub mod phy;
pub mod radio;
pub mod remote;
pub mod stack;
pub mod ue;
#[cfg(feature = "zmq")]
pub mod zmq;
