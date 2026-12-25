#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
//! `rusty_rtos_control-core`: the control laws of a joint servo, to run
//! inside a Kairos task.
//!
//! * [`frame`]: phase currents to the rotor's frame and back.
//! * [`pi`]: the PI law, limited and safe against bad samples.
//! * [`servo`]: the current, speed and position loops.
//! * [`pwm`]: a voltage vector to three duty cycles.
//! * [`rate`]: which loop is due, what it may cost, whether all of it fits.
//!
//! Nothing here waits, allocates, reads a clock or touches a register. The
//! kernel decides *when* a law runs; this crate decides *what* it answers.
//!
//! All arithmetic is `f32`, which is what the FPU of a Cortex-M4F or an
//! ESP32-S3 computes in hardware.

pub mod frame;
pub mod pi;
pub mod pwm;
pub mod rate;
pub mod servo;

/// The names a firmware wants in scope.
pub mod prelude {
    pub use crate::frame::{AlphaBeta, Angle, Dq, clarke, clarke_inverse, park, park_inverse};
    pub use crate::pi::Pi;
    pub use crate::pwm::{Duty, linear_limit, space_vector};
    pub use crate::rate::{Budget, Divider, Work, fits, seconds_per_tick};
    pub use crate::servo::{CurrentLoop, CurrentStep, PositionLoop, SpeedLoop};
}
