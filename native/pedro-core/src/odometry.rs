// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::math::{Motion, Pose, Vec2, wrap};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug)]
pub struct ThreeWheel {
    pub left_y: f64,
    pub right_y: f64,
    pub lateral_x: f64,
    pub distance_per_forward_tick: f64,
    pub distance_per_lateral_tick: f64,
    pub turn_scale: f64,
}

impl ThreeWheel {
    pub fn update(
        self,
        pose: Pose,
        ticks: [f64; 3],
        imu_delta: Option<f64>,
        dt: f64,
    ) -> Result<Motion, &'static str> {
        let [left, right, lateral] = ticks;
        let width = self.left_y - self.right_y;
        if width == 0.0 {
            return Err("parallel odometry wheels require distinct lateral offsets");
        }
        let differential = (right - left) / width;
        let body = Vec2::new(
            self.distance_per_forward_tick * (right * self.left_y - left * self.right_y) / width,
            self.distance_per_lateral_tick * (lateral - self.lateral_x * differential),
        );
        let angular = if let Some(delta) = imu_delta {
            if !delta.is_finite() {
                return Err("invalid IMU delta");
            }
            if delta.abs() > 0.00005 {
                delta
            } else {
                self.turn_scale * differential
            }
        } else {
            self.turn_scale * differential
        };
        integrate(pose, body, angular, dt)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TwoWheel {
    pub offsets: Vec2,
    pub distance_per_tick: Vec2,
}

impl TwoWheel {
    pub fn update(
        self,
        pose: Pose,
        ticks: Vec2,
        imu_delta: f64,
        dt: f64,
    ) -> Result<Motion, &'static str> {
        let body = Vec2::new(
            self.distance_per_tick.x * ticks.x,
            self.distance_per_tick.y * ticks.y,
        ) - self.offsets * imu_delta;
        integrate(pose, body, imu_delta, dt)
    }
}

pub fn imu_delta(previous: f64, current: f64) -> f64 {
    let delta = wrap(current - previous);
    if delta > PI { delta - TAU } else { delta }
}

/// Signed encoder delta with 32-bit rollover, before applying the pod direction.
pub fn encoder_delta(previous: i32, current: i32) -> f64 {
    f64::from(current.wrapping_sub(previous))
}

fn integrate(pose: Pose, body: Vec2, angular: f64, dt: f64) -> Result<Motion, &'static str> {
    if !pose.finite() || !body.finite() || !angular.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return Err("invalid odometry reading");
    }
    let (linear, cross) = if angular.abs() < 0.001 {
        (1.0 - angular * angular / 6.0, angular / 2.0)
    } else {
        let (sin, cos) = angular.sin_cos();
        (sin / angular, (1.0 - cos) / angular)
    };
    let field = (body * linear + body.normal() * cross).rotate(pose.heading);
    let motion = Motion {
        pose: Pose::new(pose.position + field, pose.heading + angular),
        field_velocity: field / dt,
        angular_velocity: angular / dt,
    };
    if motion.finite() {
        Ok(motion)
    } else {
        Err("odometry result overflows")
    }
}
