// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
#[derive(Clone, Copy, Debug, Default)]
pub struct Gains {
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub target: f64,
    pub static_target: f64,
}

impl Gains {
    pub fn finite(self) -> bool {
        [self.p, self.i, self.d, self.target, self.static_target]
            .into_iter()
            .all(f64::is_finite)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Controller {
    previous_time: f64,
    previous_error: Option<f64>,
    integral: f64,
}

impl Controller {
    pub fn reset(&mut self, now: f64) {
        *self = Self {
            previous_time: now,
            ..Self::default()
        };
    }

    pub fn calculate(
        &mut self,
        gains: Gains,
        target: f64,
        error: f64,
        velocity: Option<f64>,
        now: f64,
    ) -> f64 {
        let dt = now - self.previous_time;
        self.previous_time = now;
        let mut derivative = 0.0;
        if dt > 1e-3 {
            self.integral += error * dt;
            derivative = velocity.map_or_else(
                || {
                    self.previous_error
                        .map_or(0.0, |previous| (error - previous) / dt)
                },
                |velocity| -velocity,
            );
            self.previous_error = Some(error);
        }
        error * gains.p
            + self.integral * gains.i
            + derivative * gains.d
            + target * gains.target
            + sign(target) * gains.static_target
    }
}

pub(crate) fn sign(value: f64) -> f64 {
    if value == 0.0 { value } else { value.signum() }
}
