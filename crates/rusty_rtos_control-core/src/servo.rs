//! The three loops of a joint servo: current, speed and position.
//!
//! Each is one call that computes and returns. None of them waits, reads a
//! clock or knows about a task: Kairos decides when they run.

// Derived from Apache-2.0 code and changed. See NOTICE.

use crate::frame::{AlphaBeta, Angle, Dq, clarke, park, park_inverse};
use crate::pi::Pi;
use crate::pwm::{Duty, linear_limit, space_vector};

/// What one step of the current loop decided.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurrentStep {
    /// What to write to the PWM timer.
    pub duty: Duty,
    /// The voltage asked for, in the rotor's frame.
    pub voltage: Dq,
    /// The current measured, in the rotor's frame.
    pub current: Dq,
}

/// The field-oriented current loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurrentLoop {
    d: Pi,
    q: Pi,
}

impl CurrentLoop {
    /// Gains in V/A and V/(A s); `limit` is the most either axis may ask
    /// for, in volts.
    #[must_use]
    pub const fn new(kp: f32, ki: f32, limit: f32) -> Self {
        Self {
            d: Pi::new(kp, ki, limit),
            q: Pi::new(kp, ki, limit),
        }
    }

    /// One step.
    ///
    /// * `want`: the current to hold, usually `d` zero and `q` from
    ///   [`SpeedLoop`].
    /// * `ia`, `ib`: two measured phase currents, in amperes.
    /// * `at`: the rotor's electrical angle.
    /// * `bus`: the DC bus voltage.
    /// * `dt`: seconds since the last step.
    ///
    /// The two axes may each ask for their limit at once, which together can
    /// be more than the bus can make. The vector is then shortened to what
    /// it can make, keeping its direction, so torque falls but the field
    /// does not turn away from where it was aimed.
    ///
    /// If a current or the angle is not a finite number the step is refused:
    /// the duty is [`Duty::NEUTRAL`] and the state is kept.
    pub fn update(
        &mut self,
        want: Dq,
        ia: f32,
        ib: f32,
        at: Angle,
        bus: f32,
        dt: f32,
    ) -> CurrentStep {
        // An angle that is not finite makes both of these not finite too.
        let current = park(clarke(ia, ib), at);
        if !(current.d.is_finite() && current.q.is_finite()) {
            return CurrentStep {
                duty: Duty::NEUTRAL,
                voltage: Dq::default(),
                current,
            };
        }
        let asked = Dq {
            d: self.d.update(want.d, current.d, dt),
            q: self.q.update(want.q, current.q, dt),
        };
        let voltage = shorten(asked, linear_limit(bus));
        let stator: AlphaBeta = park_inverse(voltage, at);
        CurrentStep {
            duty: space_vector(stator, bus),
            voltage,
            current,
        }
    }

    /// Forget both integrals. Call it when the drive is switched off.
    pub fn reset(&mut self) {
        self.d.reset();
        self.q.reset();
    }
}

/// `v` at most `limit` long, in the same direction. Nothing at all if the
/// limit is not positive.
fn shorten(v: Dq, limit: f32) -> Dq {
    let square = v.d * v.d + v.q * v.q;
    let scale = if limit > 0.0 {
        if square <= limit * limit {
            return v;
        }
        limit / libm::sqrtf(square)
    } else {
        0.0
    };
    Dq {
        d: v.d * scale,
        q: v.q * scale,
    }
}

/// The speed loop: speed error in, torque current out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpeedLoop {
    law: Pi,
}

impl SpeedLoop {
    /// `limit` is the most current it may ask for, in amperes.
    #[must_use]
    pub const fn new(kp: f32, ki: f32, limit: f32) -> Self {
        Self {
            law: Pi::new(kp, ki, limit),
        }
    }

    /// One step. Answers the `q` current for [`CurrentLoop::update`].
    pub fn update(&mut self, want: f32, measured: f32, dt: f32) -> f32 {
        self.law.update(want, measured, dt)
    }

    /// Forget the integral.
    pub fn reset(&mut self) {
        self.law.reset();
    }

    /// Whether it is asking for all the current it may.
    #[must_use]
    pub const fn is_limited(&self) -> bool {
        self.law.is_limited()
    }
}

/// The position loop: position error in, speed out.
///
/// Damping acts on the measured position and not on the error, so a jump in
/// the target does not kick the motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionLoop {
    kp: f32,
    kd: f32,
    limit: f32,
    last: Option<f32>,
    output: f32,
}

impl PositionLoop {
    /// `kp` in 1/s, `kd` without a unit; `limit` is the highest speed it may
    /// ask for. A limit that is negative or not a number is taken as zero.
    #[must_use]
    pub const fn new(kp: f32, kd: f32, limit: f32) -> Self {
        let limit = if limit > 0.0 { limit } else { 0.0 };
        Self {
            kp,
            kd,
            limit,
            last: None,
            output: 0.0,
        }
    }

    /// One step. Answers the speed for [`SpeedLoop::update`].
    ///
    /// A step whose result would not be finite, or whose `dt` is not
    /// positive, is refused as [`Pi::update`] refuses one.
    pub fn update(&mut self, want: f32, measured: f32, dt: f32) -> f32 {
        let rate = self.last.map_or(0.0, |last| (measured - last) / dt);
        let raw = self.kp * (want - measured) - self.kd * rate;
        if !(dt > 0.0 && dt.is_finite() && raw.is_finite()) {
            return self.output;
        }
        self.last = Some(measured);
        self.output = raw.clamp(-self.limit, self.limit);
        self.output
    }

    /// Forget the last position.
    pub fn reset(&mut self) {
        self.last = None;
        self.output = 0.0;
    }
}
