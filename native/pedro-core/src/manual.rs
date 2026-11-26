// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::{
    controller::{Controller, Gains},
    drive::Drive,
    math::{Motion, Vec2, signed},
};

pub fn field_centric(input: Drive, heading: f64, offset: f64) -> Drive {
    Drive::new(input.translation.rotate(-(heading + offset)), input.turn)
}

pub fn heading_lock(
    input: Drive,
    motion: Motion,
    target: f64,
    controller: &mut Controller,
    gains: Gains,
    time: f64,
) -> Drive {
    let error = signed(target - motion.pose.heading);
    let turn = controller.calculate(gains, target, error, Some(motion.angular_velocity), time);
    Drive::new(input.translation, turn)
}

#[derive(Clone, Copy, Debug)]
pub struct PredictiveHeadingLock {
    pub coefficients: Vec2,
    pub strength: f64,
    pub gains: Gains,
}

impl PredictiveHeadingLock {
    pub fn apply(
        self,
        input: Drive,
        motion: Motion,
        target: f64,
        controller: &mut Controller,
        time: f64,
    ) -> Drive {
        let omega = motion.angular_velocity;
        let displacement = self.coefficients.x * omega + self.coefficients.y * omega * omega.abs();
        let error = signed(target - motion.pose.heading) - displacement;
        let turn = controller
            .calculate(self.gains, 0.0, error, None, time)
            .clamp(-0.3, 1.0)
            * self.strength;
        Drive::new(input.translation, turn)
    }
}
