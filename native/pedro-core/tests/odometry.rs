use pedro_core::{
    math::{Pose, Vec2},
    odometry::{ThreeWheel, TwoWheel, encoder_delta, imu_delta},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[test]
fn forward_encoder_travel_respects_the_initial_field_heading() {
    let localizer = ThreeWheel {
        left_y: 2.0,
        right_y: -2.0,
        lateral_x: 0.0,
        distance_per_forward_tick: 0.1,
        distance_per_lateral_tick: 0.2,
        turn_scale: 0.1,
    };
    let initial = Pose::new(Vec2::new(2.0, 3.0), FRAC_PI_2);
    let motion = localizer
        .update(initial, [10.0, 10.0, 0.0], None, 0.5)
        .unwrap();
    assert!((motion.pose.position - Vec2::new(2.0, 4.0)).norm() < 1e-12);
    assert!((motion.field_velocity - Vec2::new(0.0, 2.0)).norm() < 1e-12);
}

#[test]
fn imu_wrap_and_pod_geometry_cancel_translation_in_a_spin() {
    let localizer = TwoWheel {
        offsets: Vec2::new(2.0, -3.0),
        distance_per_tick: Vec2::new(0.01, 0.01),
    };
    let angular = imu_delta(TAU - 0.1, 0.1);
    let motion = localizer
        .update(Pose::default(), Vec2::new(40.0, -60.0), angular, 0.1)
        .unwrap();
    assert!(motion.pose.position.norm() < 1e-12);
    assert!((motion.angular_velocity - 2.0).abs() < 1e-12);
    assert_eq!(imu_delta(0.0, PI), PI);
    assert_eq!(encoder_delta(i32::MAX, i32::MIN), 1.0);
    assert!(
        localizer
            .update(Pose::default(), Vec2::ZERO, 0.0, 0.0)
            .is_err()
    );
}
