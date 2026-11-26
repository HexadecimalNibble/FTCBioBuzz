// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::math::Vec2;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drive {
    pub translation: Vec2,
    pub turn: f64,
}

impl Drive {
    pub const ZERO: Self = Self::new(Vec2::ZERO, 0.0);

    pub const fn new(translation: Vec2, turn: f64) -> Self {
        Self { translation, turn }
    }

    pub fn finite(self) -> bool {
        self.translation.finite() && self.turn.is_finite()
    }

    pub fn mecanum(self) -> [f64; 4] {
        let Vec2 {
            x: forward,
            y: strafe,
        } = self.translation;
        let turn = self.turn;
        [
            forward - strafe - turn,
            forward + strafe + turn,
            forward + strafe - turn,
            forward - strafe + turn,
        ]
    }

    pub fn wheels(self, max_power: f64) -> [f64; 4] {
        let raw = self.mecanum();
        let magnitude = raw.iter().fold(1.0_f64, |max, power| max.max(power.abs()));
        raw.map(|power| power / magnitude * max_power)
    }

    pub fn max_scaling(self, delta: Self) -> f64 {
        let mut lambda = 1.0;
        for (current, change) in self.mecanum().into_iter().zip(delta.mecanum()) {
            if change.abs() >= 1e-9 {
                for boundary in [1.0, -1.0] {
                    let intercept = (boundary - current) / change;
                    if intercept >= 0.0 && intercept < lambda {
                        lambda = intercept;
                    }
                }
            }
        }
        lambda
    }
}
