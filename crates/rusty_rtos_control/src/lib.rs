#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
//! `rusty_rtos_control` — Motor control laws for Kairos: field-oriented current, speed and position loops, space-vector PWM, exact rate dividers and execution budgets. no_std, no allocator, forbid(unsafe).
//!
//! This is the facade: it re-exports the `no_std` core. Depend on this crate;
//! reach into the sub-crates only when you are building a port or a backend.
//!
//! Part of Kairos (Remade With Rust). Plan: `docs/plans/rusty_rtos_control.md`.

pub use rusty_rtos_control_core::*;

/// The names a firmware wants in scope.
pub mod prelude {
    pub use rusty_rtos_control_core::prelude::*;
}

// The README is the example a user copies, so it is compiled and run.
#[cfg(doctest)]
#[doc = include_str!("../../../README.md")]
struct Readme;
