use pedro_core::{
    controller::{Controller, Gains},
    drive::Drive,
    manual::PredictiveHeadingLock,
    math::{Motion, Vec2},
};

#[test]
fn predictive_turn_limit_precedes_strength_in_pedro_3_0_2() {
    let mut controller = Controller::default();
    let lock = PredictiveHeadingLock {
        coefficients: Vec2::ZERO,
        strength: 0.5,
        gains: Gains {
            p: 2.0,
            ..Gains::default()
        },
    };
    let motion = Motion {
        angular_velocity: 1.0,
        ..Motion::default()
    };
    assert_eq!(
        lock.apply(Drive::ZERO, motion, -1.0, &mut controller, 0.01)
            .turn,
        -0.15
    );
}

#[test]
fn pid_short_calls_update_clock_but_leave_integral_and_derivative_state() {
    let gains = Gains {
        p: 1.0,
        i: 1.0,
        d: 0.01,
        ..Gains::default()
    };
    let mut controller = Controller::default();
    assert_eq!(controller.calculate(gains, 0.0, 2.0, None, 0.001), 2.0);
    assert_eq!(controller.calculate(gains, 0.0, 3.0, None, 0.002), 3.0);
    let first = controller.calculate(gains, 0.0, 4.0, Some(2.0), 0.004);
    assert!((first - (4.0 + 0.008 - 0.02)).abs() < 1e-12);
    let second = controller.calculate(gains, 0.0, 5.0, None, 0.006);
    assert!((second - (5.0 + 0.018 + 5.0)).abs() < 1e-12);
}
