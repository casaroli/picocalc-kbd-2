//! Wire protocol for the ClockworkPi PicoCalc keyboard co-processor.
//!
//! Two protocols share one STM32F103 using the I²C v1 peripheral's dual
//! own-address feature (OAR1 + OAR2/ENDUAL):
//!
//! * [`legacy`] at `0x1F` -- a bug-compatible model of the stock BIOS v1.6, so
//!   PicoMite, MicroPython, FUZIX, uLisp and picocalc-nx keep working.
//! * [`v2`] at `0x1E` -- event-driven, burst reads, no mandatory delay.
//!
//! **Firmware detection is a probe of `0x1E`.** A NACK means stock firmware
//! and the host should fall back to polling `0x1F`.
//!
//! This crate is deliberately dependency-free and `no_std`: it compiles into
//! the firmware and into host unit tests unchanged, so the byte-level
//! behaviour can be pinned by tests that need no hardware.

#![no_std]
#![forbid(unsafe_code)]

pub mod event;
pub mod keycode;
pub mod keymap;
pub mod legacy;
pub mod pmu;
pub mod state;
pub mod v2;

pub use event::{KeyEvent, KeyState};
pub use state::{Action, Keyboard};
