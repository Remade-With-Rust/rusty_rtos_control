//! The proportional-integral law every loop here is built from.

// Derived from Apache-2.0 code and changed. See NOTICE.

/// A PI controller with a symmetric output limit.
///
/// The integral stops growing while the output is limited in the direction
/// of the error, so a long push against the limit does not have to be undone
/// before the output moves again.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pi {
    kp: f32,
    ki: f32,
    limit: f32,
    integral: f32,
    output: f32,
    limited: bool,
}

impl Pi {
    /// `kp` and `ki` are the gains; the output stays within `-limit..=limit`.
    ///
    /// A limit that is negative or not a number is taken as zero: the law is
    /// then off, which is the safe reading of a bad limit.
    #[must_use]
    pub const fn new(kp: f32, ki: f32, limit: f32) -> Self {
        let limit = if limit > 0.0 { limit } else { 0.0 };
        Self {
            kp,
            ki,
            limit,
            integral: 0.0,
            output: 0.0,
            limited: false,
        }
    }

    /// One step of `dt` seconds. Answers the new output.
    ///
    /// If the error is not finite, or `dt` is not a positive finite number,
    /// the step is refused: the state is kept and the last output is
    /// answered again. One bad sensor sample therefore cannot leave a
    /// not-a-number in the integral, where it would stay for good.
    pub fn update(&mut self, reference: f32, measured: f32, dt: f32) -> f32 {
        let error = reference - measured;
        let proportional = self.kp * error;
        let step = self.ki * error * dt;
        let positive = dt > 0.0 && dt.is_finite();
        if !(positive && proportional.is_finite() && step.is_finite()) {
            return self.output;
        }

        let raw = proportional + self.integral;
        let beyond = raw - raw.clamp(-self.limit, self.limit);
        // Integrate unless the output is past its limit on the error's side.
        if beyond == 0.0 || (beyond > 0.0) != (error > 0.0) {
            // The integral alone never needs to exceed the limit.
            self.integral = (self.integral + step).clamp(-self.limit, self.limit);
        }

        let raw = proportional + self.integral;
        self.output = raw.clamp(-self.limit, self.limit);
        self.limited = raw != self.output;
        self.output
    }

    /// Forget the integral and the last output.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.output = 0.0;
        self.limited = false;
    }

    /// Whether the last output was held at the limit.
    #[must_use]
    pub const fn is_limited(&self) -> bool {
        self.limited
    }

    /// The last output.
    #[must_use]
    pub const fn output(&self) -> f32 {
        self.output
    }
}
