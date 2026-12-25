//! From a voltage vector to three duty cycles.

// Derived from Apache-2.0 code and changed. See NOTICE.

use crate::frame::{AlphaBeta, clarke_inverse};

/// The fraction of a PWM period each high-side switch is on, `0.0..=1.0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Duty {
    /// Phase A.
    pub a: f32,
    /// Phase B.
    pub b: f32,
    /// Phase C.
    pub c: f32,
}

impl Duty {
    /// All three phases at half: no voltage across the motor.
    pub const NEUTRAL: Self = Self {
        a: 0.5,
        b: 0.5,
        c: 0.5,
    };
}

/// Space-vector modulation of `v`, in volts, from a bus of `bus` volts.
///
/// The motor sees exactly `v` as long as its length is at most
/// `bus / sqrt(3)`; see [`linear_limit`]. Past that the duties are held to
/// their range and the voltage falls short.
///
/// A bus that is not positive, or a value that is not finite, answers
/// [`Duty::NEUTRAL`].
#[must_use]
pub fn space_vector(v: AlphaBeta, bus: f32) -> Duty {
    let (a, b, c) = clarke_inverse(v);
    // Centring the three between the rails is what makes room for the last
    // 15 % that a plain sine cannot reach.
    let centre = 0.5 * (a.min(b).min(c) + a.max(b).max(c));
    let scale = 1.0 / bus;
    let duty = |phase: f32| 0.5 + (phase - centre) * scale;
    let out = Duty {
        a: duty(a),
        b: duty(b),
        c: duty(c),
    };
    if !(bus > 0.0 && out.a.is_finite() && out.b.is_finite() && out.c.is_finite()) {
        return Duty::NEUTRAL;
    }
    Duty {
        a: out.a.clamp(0.0, 1.0),
        b: out.b.clamp(0.0, 1.0),
        c: out.c.clamp(0.0, 1.0),
    }
}

/// The longest voltage vector [`space_vector`] makes exactly, in volts.
#[must_use]
pub fn linear_limit(bus: f32) -> f32 {
    bus * 0.577_350_26
}
