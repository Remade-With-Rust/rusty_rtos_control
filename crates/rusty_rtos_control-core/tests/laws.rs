//! Each law against what it is for, not against its own arithmetic.
#![allow(
    clippy::unwrap_used,
    clippy::arithmetic_side_effects,
    clippy::indexing_slicing
)]
#![allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::float_cmp
)]

use core::num::NonZeroU32;

use rusty_rtos_control_core::prelude::*;
use rusty_rtos_core::config::{Config, DefaultConfig};

const TURN: f32 = core::f32::consts::TAU;

fn every(n: u32) -> NonZeroU32 {
    NonZeroU32::new(n).unwrap()
}

/// What the motor sees: each phase against the average of the three.
fn applied(d: Duty, bus: f32) -> [f32; 3] {
    let mean = (d.a + d.b + d.c) / 3.0;
    [d.a, d.b, d.c].map(|x| (x - mean) * bus)
}

#[test]
fn the_frames_agree_with_a_rotating_current() {
    // 3 A peak, leading the rotor by 90 degrees: all torque and no flux.
    for step in 0..720 {
        let theta = TURN * step as f32 / 720.0;
        let (ia, ib) = (-3.0 * theta.sin(), -3.0 * (theta - TURN / 3.0).sin());
        let v = park(clarke(ia, ib), Angle::new(theta));
        assert!(
            v.d.abs() < 1e-5 && (v.q - 3.0).abs() < 1e-5,
            "{step}: {v:?}"
        );
    }
}

#[test]
fn the_frames_undo_each_other() {
    for step in 0..360 {
        let at = Angle::new(TURN * step as f32 / 360.0 - 3.0);
        let v = Dq { d: 1.25, q: -7.5 };
        let (a, b, c) = clarke_inverse(park_inverse(v, at));
        assert!((a + b + c).abs() < 1e-5);
        let back = park(clarke(a, b), at);
        assert!(
            (back.d - v.d).abs() < 1e-5 && (back.q - v.q).abs() < 1e-5,
            "{step}: {back:?}"
        );
    }
}

#[test]
fn the_motor_sees_the_voltage_that_was_asked_for() {
    let bus = 24.0;
    for length in [0.0, 1.0, 6.0, linear_limit(bus) * 0.9999] {
        for step in 0..360 {
            let at = Angle::new(TURN * step as f32 / 360.0);
            let v = park_inverse(Dq { d: 0.0, q: length }, at);
            let want = clarke_inverse(v);
            let got = applied(space_vector(v, bus), bus);
            for (g, w) in got.into_iter().zip([want.0, want.1, want.2]) {
                assert!(
                    (g - w).abs() < 1e-4,
                    "{length} V at {step}: {got:?}, not {want:?}"
                );
            }
        }
    }
}

#[test]
fn the_linear_limit_is_the_limit() {
    // A little past it, some angle must fall short.
    let bus = 24.0;
    let short = (0..360).any(|step| {
        let v = park_inverse(
            Dq {
                d: 0.0,
                q: linear_limit(bus) * 1.02,
            },
            Angle::new(TURN * step as f32 / 360.0),
        );
        (applied(space_vector(v, bus), bus)[0] - v.alpha).abs() > 1e-3
    });
    assert!(short);
}

#[test]
fn a_bad_bus_or_voltage_is_neutral() {
    let v = AlphaBeta {
        alpha: 3.0,
        beta: 1.0,
    };
    for bus in [0.0, -24.0, f32::NAN] {
        assert_eq!(space_vector(v, bus), Duty::NEUTRAL, "{bus}");
    }
    for x in [f32::NAN, f32::INFINITY] {
        assert_eq!(
            space_vector(
                AlphaBeta {
                    alpha: x,
                    beta: 0.0
                },
                24.0
            ),
            Duty::NEUTRAL
        );
    }
}

#[test]
fn the_integral_does_not_wind_up() {
    let mut law = Pi::new(0.1, 10.0, 1.0);
    for _ in 0..100_000 {
        assert!(law.update(100.0, 0.0, 1e-3) <= 1.0);
    }
    assert!(law.is_limited());
    // The error turns round: the output must leave the limit at once.
    assert!(law.update(0.0, 5.0, 1e-3) < 0.5);
}

#[test]
fn the_integral_waits_while_the_error_alone_fills_the_output() {
    let mut law = Pi::new(1.0, 10.0, 1.0);
    for _ in 0..1000 {
        assert_eq!(law.update(100.0, 0.0, 1e-3), 1.0);
    }
    // On target, so what is left is the integral.
    assert_eq!(law.update(0.0, 0.0, 1e-3), 0.0);
}

#[test]
fn one_long_step_does_not_overfill_the_integral() {
    let mut law = Pi::new(0.0, 1000.0, 1.0);
    assert_eq!(law.update(100.0, 0.0, 1.0), 1.0);
    assert_eq!(law.update(0.0, 0.001, 1.0), 0.0);
}

#[test]
fn the_damping_opposes_the_motion_that_was_measured() {
    let mut law = PositionLoop::new(0.0, 0.5, 100.0);
    let _ = law.update(9.0, 1.0, 0.1);
    assert_eq!(law.update(9.0, 3.0, 0.1), -10.0);
    assert_eq!(law.update(9.0, 2.0, 0.1), 5.0);
}

#[test]
fn a_bad_sample_leaves_no_trace() {
    let (mut hit, mut clean) = (Pi::new(1.0, 50.0, 10.0), Pi::new(1.0, 50.0, 10.0));
    let _ = (hit.update(1.0, 0.0, 1e-3), clean.update(1.0, 0.0, 1e-3));
    for (measured, dt) in [
        (f32::NAN, 1e-3),
        (f32::INFINITY, 1e-3),
        (0.5, 0.0),
        (0.5, -1.0),
        (0.5, f32::NAN),
        (0.5, f32::INFINITY),
    ] {
        assert_eq!(hit.update(1.0, measured, dt), clean.output());
    }
    assert_eq!(hit, clean);

    let mut place = PositionLoop::new(4.0, 0.1, 50.0);
    let before = place.update(1.0, 0.0, 1e-3);
    let kept = place;
    assert_eq!(place.update(1.0, f32::NAN, 1e-3), before);
    assert_eq!(place.update(1.0, 0.0, 0.0), before);
    assert_eq!(place, kept);

    let mut current = CurrentLoop::new(1.0, 100.0, 12.0);
    let want = Dq { d: 0.0, q: 1.0 };
    let at = Angle::new(0.3);
    // Already driving, so that holding the last voltage would show.
    let running = current.update(want, 0.0, 0.0, at, 24.0, 5e-5);
    assert_ne!(running.duty, Duty::NEUTRAL);
    let kept = current;
    assert_eq!(
        current.update(want, f32::NAN, 0.0, at, 24.0, 5e-5).duty,
        Duty::NEUTRAL
    );
    let lost = Angle::new(f32::INFINITY);
    assert_eq!(
        current.update(want, 0.0, 0.0, lost, 24.0, 5e-5).duty,
        Duty::NEUTRAL
    );
    assert_eq!(current, kept);
}

#[test]
fn a_bad_limit_turns_the_law_off() {
    for limit in [-1.0, f32::NAN] {
        assert_eq!(Pi::new(1.0, 1.0, limit).update(5.0, 0.0, 1e-3), 0.0);
        assert_eq!(
            PositionLoop::new(1.0, 0.0, limit).update(5.0, 0.0, 1e-3),
            0.0
        );
    }
}

#[test]
fn a_jump_in_the_target_does_not_kick() {
    let mut law = PositionLoop::new(2.0, 0.5, 1e6);
    let _ = law.update(0.0, 0.0, 1e-3);
    assert_eq!(law.update(1.0, 0.0, 1e-3), 2.0); // kp only
}

#[test]
fn both_axes_at_their_limit_keep_their_direction() {
    let mut law = CurrentLoop::new(100.0, 0.0, 20.0);
    let step = law.update(Dq { d: 9.0, q: 9.0 }, 0.0, 0.0, Angle::new(0.0), 24.0, 5e-5);
    let v = step.voltage;
    assert!((v.d - v.q).abs() < 1e-5);
    assert!((v.d.hypot(v.q) - linear_limit(24.0)).abs() < 1e-4, "{v:?}");
}

#[test]
fn a_divider_is_exact_for_a_million_wakes() {
    for n in [1, 2, 10, 40, 999] {
        let mut slower = Divider::new(every(n));
        for wake in 1..=1_000_000_u32 {
            assert_eq!(
                slower.wake(),
                wake.is_multiple_of(n),
                "every {n}, wake {wake}"
            );
        }
    }
}

#[test]
fn a_budget_trips_on_a_run_and_not_on_a_total() {
    let mut watch = Budget::new(100, 2);
    for _ in 0..50 {
        assert!(!watch.report(101) && !watch.report(300) && watch.report(100));
    }
    assert!(!watch.is_tripped());
    assert_eq!((watch.overruns(), watch.worst()), (100, 300));
    let _ = (watch.report(101), watch.report(101), watch.report(101));
    assert!(watch.is_tripped());
    assert!(watch.report(1) && watch.is_tripped());
    watch.reset();
    assert!(!watch.is_tripped() && watch.overruns() == 0);
}

#[test]
fn what_fits_and_what_does_not() {
    let work = |cost, period| Work {
        cost,
        period: every(period),
    };
    assert!(fits(&[]));
    assert!(fits(&[work(1, 2), work(1, 4), work(1, 4)]));
    assert!(!fits(&[
        work(1, 2),
        work(1, 4),
        work(1, 4),
        work(1, u32::MAX)
    ]));
    assert!(!fits(&[
        work(u32::MAX, 1),
        work(u32::MAX, 1),
        work(u32::MAX, 1)
    ]));
    assert!(!fits(&[work(51, 50)]));
    // Three thirds and a little: rounding shares down would let it pass.
    assert!(!fits(&[
        work(1, 3),
        work(1, 3),
        work(1, 3),
        work(1, u32::MAX)
    ]));
}

#[test]
fn a_tick_in_seconds_is_the_kernels_tick() {
    let ticks = DefaultConfig::ms_to_ticks(1000) as f32;
    assert!((seconds_per_tick::<DefaultConfig>() * ticks - 1.0).abs() < 1e-6);
}

/// A small surface-magnet motor, stepped far finer than the loop that drives
/// it. Written from the voltage equations and from nothing in the crate, in
/// `f64`, so it cannot share a mistake with what it tests.
struct Motor {
    id: f64,
    iq: f64,
    speed: f64,
    angle: f64,
}

impl Motor {
    const R: f64 = 0.5;
    const L: f64 = 0.5e-3;
    const FLUX: f64 = 0.01;
    const POLES: f64 = 4.0;
    const INERTIA: f64 = 2e-5;

    fn run(&mut self, duty: Duty, bus: f64, load: f64, dt: f64) {
        let d = [duty.a, duty.b, duty.c].map(f64::from);
        let mean = d.iter().sum::<f64>() / 3.0;
        let v = d.map(|x| (x - mean) * bus);
        let h = dt / 20.0;
        for _ in 0..20 {
            let e = self.angle * Self::POLES;
            let third = core::f64::consts::TAU / 3.0;
            let vd =
                2.0 / 3.0 * (v[0] * e.cos() + v[1] * (e - third).cos() + v[2] * (e + third).cos());
            let vq =
                -2.0 / 3.0 * (v[0] * e.sin() + v[1] * (e - third).sin() + v[2] * (e + third).sin());
            let w = self.speed * Self::POLES;
            let did = (vd - Self::R * self.id + w * Self::L * self.iq) / Self::L;
            let diq = (vq - Self::R * self.iq - w * (Self::L * self.id + Self::FLUX)) / Self::L;
            let torque = 1.5 * Self::POLES * Self::FLUX * self.iq;
            self.id += did * h;
            self.iq += diq * h;
            self.speed += (torque - load) / Self::INERTIA * h;
            self.angle += self.speed * h;
        }
    }

    fn phases(&self) -> (f32, f32) {
        let e = self.angle * Self::POLES;
        let at = |e: f64| (self.id * e.cos() - self.iq * e.sin()) as f32;
        (at(e), at(e - core::f64::consts::TAU / 3.0))
    }

    fn electrical(&self) -> Angle {
        Angle::new((self.angle * Self::POLES).rem_euclid(core::f64::consts::TAU) as f32)
    }
}

#[test]
fn the_current_loop_settles_as_its_gains_say() {
    // Gains that cancel the winding's pole: a 1 kHz first-order loop, so
    // 63 % after 159 us and within 2 % after 636 us. The rotor is held.
    let width = f64::from(TURN) * 1000.0;
    let mut law = CurrentLoop::new((Motor::L * width) as f32, (Motor::R * width) as f32, 13.0);
    let mut motor = Motor {
        id: 0.0,
        iq: 0.0,
        speed: 0.0,
        angle: 0.4,
    };
    let dt = 5e-6;
    let mut at_tau = 0.0;
    for step in 0..400 {
        let (ia, ib) = motor.phases();
        let out = law.update(Dq { d: 0.0, q: 2.0 }, ia, ib, motor.electrical(), 24.0, dt);
        motor.run(out.duty, 24.0, 0.0, f64::from(dt));
        (motor.speed, motor.angle) = (0.0, 0.4);
        if step == 31 {
            at_tau = motor.iq;
        }
        assert!(
            motor.iq < 2.1 && motor.id.abs() < 0.01,
            "{step}: {} {}",
            motor.iq,
            motor.id
        );
    }
    assert!((at_tau / 2.0 - 0.632).abs() < 0.03, "{at_tau}");
    assert!((motor.iq - 2.0).abs() < 0.01, "{}", motor.iq);
}

#[test]
fn a_joint_moves_to_its_target_and_holds_a_load() {
    // The cascade at the rates it is meant for: 50 us, 500 us and 2 ms.
    let (dt, bus) = (5e-5_f32, 24.0_f32);
    let mut current = CurrentLoop::new(1.5, 1500.0, 13.0);
    let mut speed = SpeedLoop::new(0.06, 4.0, 5.0);
    let mut place = PositionLoop::new(25.0, 0.0, 100.0);
    let (mut each_speed, mut each_place) = (Divider::new(every(10)), Divider::new(every(40)));
    let mut motor = Motor {
        id: 0.0,
        iq: 0.0,
        speed: 0.0,
        angle: 0.0,
    };
    let (mut want_speed, mut want_iq, mut highest) = (0.0, 0.0, 0.0_f64);
    for step in 0..30_000 {
        if each_place.wake() {
            want_speed = place.update(3.0, motor.angle as f32, dt * 40.0);
        }
        if each_speed.wake() {
            want_iq = speed.update(want_speed, motor.speed as f32, dt * 10.0);
        }
        let (ia, ib) = motor.phases();
        let want = Dq { d: 0.0, q: want_iq };
        let out = current.update(want, ia, ib, motor.electrical(), bus, dt);
        let load = if step > 15_000 { 0.1 } else { 0.0 };
        motor.run(out.duty, f64::from(bus), load, f64::from(dt));
        highest = highest.max(motor.angle);
    }
    assert!((motor.angle - 3.0).abs() < 0.01, "{}", motor.angle);
    assert!(highest < 3.15, "overshoot to {highest}");
    // Holding 0.1 N m takes 0.1 / (1.5 * 4 * 0.01) A.
    assert!((motor.iq - 0.1 / 0.06).abs() < 0.05, "{}", motor.iq);
}
