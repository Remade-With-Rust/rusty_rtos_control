//! The reference frames of a three-phase motor, and the moves between them.
//!
//! All of them keep amplitude: a 1 A peak phase current is a 1 A vector.

// Derived from Apache-2.0 code and changed. See NOTICE.

const SQRT3_OVER_2: f32 = 0.866_025_4;
const ONE_OVER_SQRT3: f32 = 0.577_350_26;

/// A vector in the frame of the stator.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AlphaBeta {
    /// Along phase A.
    pub alpha: f32,
    /// A quarter turn ahead of `alpha`.
    pub beta: f32,
}

/// A vector in the frame that turns with the rotor.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Dq {
    /// Along the magnet: flux.
    pub d: f32,
    /// A quarter turn ahead of `d`: torque.
    pub q: f32,
}

/// An electrical angle, held as its sine and cosine.
///
/// A control step turns the currents into the rotor's frame and the voltages
/// back out of it at one angle. Taking the angle once and passing this pays
/// for one sine and cosine instead of two.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Angle {
    sin: f32,
    cos: f32,
}

impl Angle {
    /// From radians.
    #[must_use]
    pub fn new(radians: f32) -> Self {
        let (sin, cos) = libm::sincosf(radians);
        Self { sin, cos }
    }
}

/// Phase currents to the stator frame, from two sensors.
///
/// The third current is taken as `-(a + b)`, which holds for a motor whose
/// star point is not connected.
#[must_use]
pub fn clarke(a: f32, b: f32) -> AlphaBeta {
    AlphaBeta {
        alpha: a,
        beta: (a + 2.0 * b) * ONE_OVER_SQRT3,
    }
}

/// The stator frame back to the three phases, `(a, b, c)`.
#[must_use]
pub fn clarke_inverse(v: AlphaBeta) -> (f32, f32, f32) {
    let half = -0.5 * v.alpha;
    let side = SQRT3_OVER_2 * v.beta;
    (v.alpha, half + side, half - side)
}

/// The stator frame to the rotor frame.
#[must_use]
pub fn park(v: AlphaBeta, at: Angle) -> Dq {
    Dq {
        d: v.alpha * at.cos + v.beta * at.sin,
        q: v.beta * at.cos - v.alpha * at.sin,
    }
}

/// The rotor frame to the stator frame.
#[must_use]
pub fn park_inverse(v: Dq, at: Angle) -> AlphaBeta {
    AlphaBeta {
        alpha: v.d * at.cos - v.q * at.sin,
        beta: v.d * at.sin + v.q * at.cos,
    }
}
