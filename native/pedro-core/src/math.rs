// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use std::{
    f64::consts::{PI, TAU},
    ops::{Add, Div, Mul, Sub},
};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Self = Self::new(0.0, 0.0);

    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    pub fn det(self, other: Self) -> f64 {
        self.x * other.y - self.y * other.x
    }

    pub fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }

    pub fn unit(self) -> Self {
        let length = self.norm();
        if length == 0.0 {
            Self::ZERO
        } else {
            self / length
        }
    }

    pub fn normal(self) -> Self {
        Self::new(-self.y, self.x)
    }

    pub fn angle(self) -> f64 {
        wrap(self.y.atan2(self.x))
    }

    pub fn rotate(self, angle: f64) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self::new(self.x * cos - self.y * sin, self.x * sin + self.y * cos)
    }

    pub fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
}

impl Add for Vec2 {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;
    fn mul(self, scale: f64) -> Self {
        Self::new(self.x * scale, self.y * scale)
    }
}

impl Div<f64> for Vec2 {
    type Output = Self;
    fn div(self, scale: f64) -> Self {
        Self::new(self.x / scale, self.y / scale)
    }
}

pub fn wrap(angle: f64) -> f64 {
    let remainder = angle % TAU;
    if remainder < 0.0 {
        remainder + TAU
    } else {
        remainder
    }
}

pub fn signed(angle: f64) -> f64 {
    let angle = wrap(angle);
    if angle >= PI { angle - TAU } else { angle }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub position: Vec2,
    pub heading: f64,
}

impl Pose {
    pub fn new(position: Vec2, heading: f64) -> Self {
        Self {
            position,
            heading: wrap(heading),
        }
    }

    pub fn exp(self, linear: Vec2, angular: f64) -> Self {
        let (s, c) = if angular.abs() < 1e-9 {
            (1.0, 0.0)
        } else {
            (angular.sin() / angular, (1.0 - angular.cos()) / angular)
        };
        let displacement = linear * s + linear.normal() * c;
        Self::new(
            self.position + displacement.rotate(self.heading),
            self.heading + angular,
        )
    }

    pub fn finite(self) -> bool {
        self.position.finite() && self.heading.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Motion {
    pub pose: Pose,
    pub field_velocity: Vec2,
    pub angular_velocity: f64,
}

impl Motion {
    pub fn body_velocity(self) -> Vec2 {
        self.field_velocity.rotate(-self.pose.heading)
    }

    pub fn finite(self) -> bool {
        self.pose.finite() && self.field_velocity.finite() && self.angular_velocity.is_finite()
    }
}
