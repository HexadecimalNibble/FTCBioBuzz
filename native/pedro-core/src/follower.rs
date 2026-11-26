// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::{
    controller::{Controller, Gains, sign},
    drive::Drive,
    geometry::Curve,
    math::{Motion, Pose, Vec2, signed},
    path::Path,
};
use std::{f64::consts::FRAC_PI_2, sync::Arc};

#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub heading: Gains,
    pub forward: Gains,
    pub strafe: Gains,
    pub brake: Gains,
    pub coast: Gains,
    pub heading_static: f64,
    pub maximum_velocity: Vec2,
    pub natural_deceleration: Vec2,
    pub brake_linear: [Vec2; 2],
    pub brake_quadratic: [Vec2; 2],
    pub brake_heading: Vec2,
    pub maximum_acceleration: f64,
    pub maximum_path_velocity: f64,
    pub maximum_deceleration: f64,
    pub maximum_speed_fraction: f64,
    pub maximum_deceleration_fraction: f64,
    pub coast_end_velocity: f64,
    pub brake_aggression: f64,
    pub maximum_braking_power: f64,
    pub heading_priority_fraction: f64,
    pub heading_deviation: f64,
    pub translation_deviation: f64,
    pub minimum_correction: f64,
    pub end_parameter_margin: f64,
    pub end_position_error: f64,
    pub end_heading_error: f64,
    pub end_velocity: f64,
    pub end_timeout: f64,
    pub hold_translation_scale: f64,
    pub hold_heading_scale: f64,
    pub hold_end: bool,
    pub brake_at_end: bool,
    pub skip_segments: bool,
    pub cosine_scale: bool,
}

impl Default for Config {
    /// Conservative example values. Calibrate the physical coefficients for the robot.
    fn default() -> Self {
        let proportional = |p| Gains {
            p,
            ..Gains::default()
        };
        let velocity = Gains {
            target: 0.025,
            ..Gains::default()
        };
        Self {
            heading: proportional(1.0),
            forward: proportional(0.08),
            strafe: proportional(0.08),
            brake: velocity,
            coast: velocity,
            heading_static: 0.0,
            maximum_velocity: Vec2::new(40.0, 30.0),
            natural_deceleration: Vec2::new(25.0, 35.0),
            brake_linear: [Vec2::ZERO; 2],
            brake_quadratic: [Vec2::new(0.02, 0.0), Vec2::new(0.0, 0.02)],
            brake_heading: Vec2::ZERO,
            maximum_acceleration: f64::INFINITY,
            maximum_path_velocity: f64::INFINITY,
            maximum_deceleration: f64::INFINITY,
            maximum_speed_fraction: f64::INFINITY,
            maximum_deceleration_fraction: f64::INFINITY,
            coast_end_velocity: 0.0,
            brake_aggression: 1.0,
            maximum_braking_power: 0.2,
            heading_priority_fraction: 0.5,
            heading_deviation: 11.25_f64.to_radians(),
            translation_deviation: 2.5,
            minimum_correction: 1e-3,
            end_parameter_margin: 0.025,
            end_position_error: 0.1,
            end_heading_error: 0.007,
            end_velocity: 0.1,
            end_timeout: 0.1,
            hold_translation_scale: 0.45,
            hold_heading_scale: 0.35,
            hold_end: true,
            brake_at_end: true,
            skip_segments: true,
            cosine_scale: false,
        }
    }
}

impl Config {
    fn valid(self) -> bool {
        let positive = [
            self.maximum_velocity.x,
            self.maximum_velocity.y,
            self.natural_deceleration.x,
            self.natural_deceleration.y,
            self.brake_aggression,
            self.maximum_braking_power,
            self.end_parameter_margin,
            self.end_position_error,
            self.end_heading_error,
            self.end_velocity,
        ];
        let nonnegative = [
            self.heading_priority_fraction,
            self.heading_deviation,
            self.translation_deviation,
            self.minimum_correction,
            self.end_timeout,
            self.coast_end_velocity,
            self.hold_translation_scale,
            self.hold_heading_scale,
        ];
        let limits = [
            self.maximum_acceleration,
            self.maximum_path_velocity,
            self.maximum_deceleration,
            self.maximum_speed_fraction,
            self.maximum_deceleration_fraction,
        ];
        positive.into_iter().all(|v| v.is_finite() && v > 0.0)
            && nonnegative.into_iter().all(|v| v.is_finite() && v >= 0.0)
            && limits.into_iter().all(|v| v > 0.0)
            && [
                self.heading,
                self.forward,
                self.strafe,
                self.brake,
                self.coast,
            ]
            .into_iter()
            .all(Gains::finite)
            && self
                .brake_linear
                .into_iter()
                .chain(self.brake_quadratic)
                .chain([self.brake_heading])
                .all(Vec2::finite)
            && self.heading_static.is_finite()
            && self.end_parameter_margin <= 1.0
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mode {
    Idle,
    Follow,
    Hold,
    Manual,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Stop,
    Keep,
    Drive(Drive),
}

#[derive(Clone, Copy, Debug)]
pub struct Output {
    pub action: Action,
    pub mode: Mode,
    pub segment: usize,
    pub closest_t: f64,
    pub projected_t: f64,
    pub busy: bool,
    pub braking: bool,
    pub target_velocity: f64,
}

enum Command {
    Idle,
    Follow(Arc<Path>),
    Hold(Pose, bool),
    Manual(Drive),
}

pub struct Follower {
    config: Config,
    command: Command,
    index: usize,
    closest: f64,
    projected: f64,
    previous_time: Option<f64>,
    hold_start: Option<f64>,
    busy: bool,
    braking: bool,
    target_velocity: f64,
    controllers: [Controller; 5],
}

impl Follower {
    pub fn new(config: Config) -> Result<Self, &'static str> {
        if !config.valid() {
            return Err("invalid follower configuration");
        }
        Ok(Self {
            config,
            command: Command::Idle,
            index: 0,
            closest: 0.0,
            projected: 0.0,
            previous_time: None,
            hold_start: None,
            busy: false,
            braking: false,
            target_velocity: 0.0,
            controllers: [Controller::default(); 5],
        })
    }

    pub fn follow(&mut self, path: Arc<Path>, now: f64) {
        self.command = Command::Follow(path);
        self.index = 0;
        self.reset(now);
    }

    pub fn hold(&mut self, pose: Pose, scale: bool) {
        self.command = Command::Hold(pose, scale);
    }

    pub fn manual(&mut self, drive: Drive) {
        self.command = Command::Manual(drive);
    }

    pub fn stop(&mut self) {
        self.command = Command::Idle;
        self.busy = false;
        self.braking = false;
    }

    fn reset(&mut self, now: f64) {
        self.closest = 0.0;
        self.projected = 0.0;
        self.hold_start = None;
        self.busy = true;
        self.braking = false;
        for controller in &mut self.controllers {
            controller.reset(now);
        }
    }

    pub fn tick(&mut self, motion: Motion, now: f64) -> Output {
        self.tick_with_clock(motion, now, || now)
    }

    /// Foresight's controller clocks are sampled separately from the follower clock.
    pub fn tick_with_clock(
        &mut self,
        motion: Motion,
        now: f64,
        mut clock: impl FnMut() -> f64,
    ) -> Output {
        let dt = self.previous_time.map_or(0.0, |previous| now - previous);
        let action = if motion.finite() && now.is_finite() && dt >= 0.0 {
            self.previous_time = Some(now);
            match &self.command {
                Command::Idle => Action::Stop,
                Command::Manual(drive) => Action::Drive(*drive),
                Command::Hold(pose, scale) => {
                    Action::Drive(self.calculate_hold(*pose, *scale, motion, &mut clock))
                }
                Command::Follow(path) => {
                    self.calculate_path(&Arc::clone(path), motion, dt, &mut clock)
                }
            }
        } else {
            self.stop();
            Action::Stop
        };
        let action = match action {
            Action::Drive(drive) if !drive.finite() => {
                self.stop();
                Action::Stop
            }
            action => action,
        };
        let mode = match self.command {
            Command::Idle => Mode::Idle,
            Command::Follow(_) => Mode::Follow,
            Command::Hold(..) => Mode::Hold,
            Command::Manual(_) => Mode::Manual,
        };
        Output {
            action,
            mode,
            segment: self.index,
            closest_t: self.closest,
            projected_t: self.projected,
            busy: self.busy && matches!(mode, Mode::Follow | Mode::Hold),
            braking: self.braking,
            target_velocity: self.target_velocity,
        }
    }

    fn calculate_path(
        &mut self,
        path: &Path,
        motion: Motion,
        dt: f64,
        clock: &mut impl FnMut() -> f64,
    ) -> Action {
        if self.index == path.segments().len() {
            if self.config.hold_end {
                self.hold(path.end(), false);
            } else {
                self.stop();
            }
            return Action::Keep;
        }
        let config = self.config;
        let body_velocity = motion.body_velocity();
        let projected = self.project_pose(motion, body_velocity, false);
        loop {
            let segment = &path.segments()[self.index];
            let curve = &segment.curve;
            self.closest = curve.closest(motion.pose.position, self.closest);
            if self.closest >= 1.0 - config.end_parameter_margin {
                self.index += 1;
                self.reset(clock());
                if self.index == path.segments().len() {
                    return Action::Drive(Drive::ZERO);
                }
                continue;
            }

            let tangent = curve.tangent(self.closest);
            let speed = motion.field_velocity.dot(tangent);
            self.projected = curve.closest(projected.position, self.projected);
            let projected_tangent = curve.tangent(self.projected);
            let location = curve.point(self.projected);
            let distance =
                signed_remaining(curve, self.projected, projected.position, projected_tangent);
            let velocity =
                self.brake_velocity(distance, projected_tangent.rotate(-projected.heading));
            let braking = velocity <= 0.0 || distance <= 0.0;
            if braking && config.skip_segments && self.index + 1 < path.segments().len() {
                self.index += 1;
                self.reset(clock());
                continue;
            }
            self.braking = braking && config.brake_at_end;
            let heading_error = signed(segment.heading(self.projected) - projected.heading);
            let current_error = signed(segment.heading(self.closest) - motion.pose.heading);
            let total_heading =
                self.controllers[0].calculate(config.heading, 0.0, heading_error, None, clock());
            let feedback =
                self.controllers[0].calculate(config.heading, 0.0, current_error, None, clock());
            let (feedback, feedforward) = if total_heading.abs() <= 1e-3 {
                (0.0, 0.0)
            } else if total_heading * feedback < 0.0 {
                (0.0, total_heading)
            } else if feedback.abs() >= total_heading.abs() {
                (total_heading, 0.0)
            } else {
                (feedback, total_heading - feedback)
            };
            let feedforward = feedforward + config.heading_static * turn_direction(heading_error);

            let theta = projected_tangent.angle() - projected.heading;
            let maximum = interpolate_velocity(config.maximum_velocity, theta);
            self.target_velocity = velocity.min(maximum);
            let drive_power = if self.braking {
                self.controllers[3].calculate(
                    config.brake,
                    self.target_velocity,
                    0.0,
                    None,
                    clock(),
                )
            } else {
                self.coast(curve, motion, speed, dt, theta, clock)
            };
            let mut drive = projected_tangent * drive_power;
            let (error, correction) =
                self.correction(projected, location, projected_tangent.normal(), clock);
            if config.cosine_scale {
                if self.projected <= config.end_parameter_margin {
                    let before_start = (curve.point(0.0) - projected.position).dot(tangent);
                    if before_start > 1.0 && error > config.translation_deviation {
                        drive = drive * (before_start / error);
                    }
                    if heading_error.abs() > config.heading_deviation {
                        drive = drive * cosine(heading_error, config.heading_deviation);
                    }
                } else if heading_error.abs() > 2.0 * config.heading_deviation
                    || error.abs() > 2.0 * config.translation_deviation
                {
                    drive = drive
                        * (cosine(error, config.translation_deviation)
                            * cosine(heading_error, config.heading_deviation));
                }
            }
            let priority = Drive::new(
                Vec2::ZERO,
                feedforward + feedback * config.heading_priority_fraction,
            );
            let remaining = Drive::new(
                Vec2::ZERO,
                feedback * (1.0 - config.heading_priority_fraction),
            );
            let correction = Drive::new(correction, 0.0);
            let drive = Drive::new(drive, 0.0);
            let parts = if heading_error.abs() > config.heading_deviation {
                if error.abs() > config.translation_deviation {
                    [priority, correction, remaining, drive]
                } else {
                    [priority, remaining, correction, drive]
                }
            } else {
                [priority, correction, drive, remaining]
            };
            let heading = motion.pose.heading;
            let cap = config.maximum_braking_power;
            let (sin, cos) = heading.sin_cos();
            let axis = Vec2::new(cos, sin);
            let allocation = parts.into_iter().fold(Drive::ZERO, |current, mut part| {
                part.turn = (axis * part.turn).dot(axis);
                let scale = body_power(current, heading, body_velocity, cap)
                    .max_scaling(body_power(part, heading, body_velocity, cap));
                Drive::new(
                    current.translation + part.translation * scale,
                    current.turn + part.turn * scale,
                )
            });
            return Action::Drive(body_power(allocation, heading, body_velocity, cap));
        }
    }

    fn calculate_hold(
        &mut self,
        target: Pose,
        scale: bool,
        motion: Motion,
        clock: &mut impl FnMut() -> f64,
    ) -> Drive {
        self.closest = 1.0;
        self.braking = false;
        let start = *self.hold_start.get_or_insert_with(&mut *clock);
        let body = motion.body_velocity();
        let projected = self.project_pose(motion, body, false);
        let error = signed(target.heading - projected.heading);
        let mut turn =
            self.controllers[0].calculate(self.config.heading, 0.0, error, None, clock())
                + self.config.heading_static * turn_direction(error);
        let displacement = target.position - projected.position;
        let tangent = if displacement.norm() < 1e-3 {
            Vec2::ZERO
        } else {
            displacement.unit()
        };
        let mut correction = if tangent == Vec2::ZERO {
            Vec2::ZERO
        } else {
            self.correction(projected, target.position, tangent, clock)
                .1
        };
        if self.busy && clock() - start > self.config.end_timeout
            || (signed(target.heading - motion.pose.heading).abs() < self.config.end_heading_error
                && (target.position - motion.pose.position).norm() < self.config.end_position_error
                && motion.field_velocity.dot(tangent).abs() < self.config.end_velocity)
        {
            self.busy = false;
        }
        if scale {
            correction = correction * self.config.hold_translation_scale;
            turn *= self.config.hold_heading_scale;
        }
        body_power(
            Drive::new(correction, turn),
            motion.pose.heading,
            body,
            self.config.maximum_braking_power,
        )
    }

    fn project_pose(&self, motion: Motion, body: Vec2, coast: bool) -> Pose {
        let squared = Vec2::new(body.x * body.x.abs(), body.y * body.y.abs());
        let c = self.config;
        let linear = if coast {
            Vec2::new(
                squared.x / c.natural_deceleration.x,
                squared.y / c.natural_deceleration.y,
            ) * 0.5
        } else {
            Vec2::new(c.brake_linear[0].dot(body), c.brake_linear[1].dot(body))
                + Vec2::new(
                    c.brake_quadratic[0].dot(squared),
                    c.brake_quadratic[1].dot(squared),
                )
        };
        let omega = motion.angular_velocity;
        let angle = omega * omega.abs() * c.brake_heading.y + omega * c.brake_heading.x;
        motion.pose.exp(linear, angle)
    }

    fn brake_velocity(&self, distance: f64, tangent: Vec2) -> f64 {
        let c = self.config;
        let x = tangent.x.abs();
        let y = tangent.y.abs();
        let a = c.brake_quadratic[0].x * x.powi(3) + c.brake_quadratic[1].y * y.powi(3);
        let b = c.brake_linear[0].x * x.powi(2) + c.brake_linear[1].y * y.powi(2);
        let constant = -distance.abs() / c.brake_aggression;
        if distance == 0.0 {
            return 0.0;
        }
        let q = -0.5 * (b + (b * b - 4.0 * a * constant).sqrt().copysign(b));
        let speed = if a == 0.0 {
            if b > 0.0 {
                -constant / b
            } else {
                f64::INFINITY
            }
        } else {
            (q / a).max(constant / q)
        };
        speed * sign(distance)
    }

    fn coast(
        &mut self,
        curve: &Curve,
        motion: Motion,
        speed: f64,
        dt: f64,
        theta: f64,
        clock: &mut impl FnMut() -> f64,
    ) -> f64 {
        let c = self.config;
        let maximum = interpolate_velocity(c.maximum_velocity, theta);
        let mut target = maximum
            .min(c.maximum_path_velocity)
            .min(c.maximum_speed_fraction * maximum);
        if c.maximum_acceleration.is_finite() {
            target = target.min(speed + c.maximum_acceleration * dt);
        }
        let mut feedforward = target;
        let natural = interpolate_acceleration(c.natural_deceleration, theta);
        let deceleration = c
            .maximum_deceleration
            .min(c.maximum_deceleration_fraction * natural);
        if deceleration.is_finite() {
            let projected = self.project_pose(motion, motion.body_velocity(), true);
            let t = curve.closest(projected.position, 0.0);
            let distance = signed_remaining(curve, t, projected.position, curve.tangent(t));
            let discriminant = c.coast_end_velocity.powi(2) + 2.0 * deceleration * distance;
            let excess_squared = -2.0 * natural * distance;
            let excess = excess_squared.abs().sqrt() * sign(excess_squared);
            target = target.min(discriminant.abs().sqrt() * sign(discriminant));
            feedforward = feedforward.min((c.coast_end_velocity - excess).max(0.0));
        }
        self.target_velocity = target;
        if target >= maximum {
            1.0
        } else {
            self.controllers[4]
                .calculate(c.coast, feedforward, target.max(0.0), None, clock())
                .max(0.0)
        }
    }

    fn correction(
        &mut self,
        pose: Pose,
        target: Vec2,
        normal: Vec2,
        clock: &mut impl FnMut() -> f64,
    ) -> (f64, Vec2) {
        let normal_squared = normal.dot(normal);
        if normal_squared == 0.0 {
            return (0.0, Vec2::ZERO);
        }
        let displacement = normal * ((target - pose.position).dot(normal) / normal_squared);
        let distance = displacement.norm();
        if distance == 0.0 || distance < self.config.minimum_correction {
            return (0.0, Vec2::ZERO);
        }
        let error = displacement.rotate(-pose.heading);
        let power = Vec2::new(
            self.controllers[1].calculate(self.config.forward, 0.0, error.x, None, clock()),
            self.controllers[2].calculate(self.config.strafe, 0.0, error.y, None, clock()),
        );
        (
            distance,
            (error * (power.dot(error) / error.dot(error))).rotate(pose.heading),
        )
    }
}

fn signed_remaining(curve: &Curve, t: f64, query: Vec2, tangent: Vec2) -> f64 {
    let remaining = curve.remaining(t);
    if remaining <= 0.01 {
        tangent.dot(curve.point(t) - query)
    } else {
        remaining
    }
}

fn interpolate_velocity(limits: Vec2, angle: f64) -> f64 {
    let (sin, cos) = angle.sin_cos();
    1.0 / (cos.abs() / limits.x + sin.abs() / limits.y)
}

fn interpolate_acceleration(limits: Vec2, angle: f64) -> f64 {
    let (sin, cos) = angle.sin_cos();
    1.0 / (cos.abs().powi(3) / limits.x + sin.abs().powi(3) / limits.y)
}

fn turn_direction(error: f64) -> f64 {
    if error >= 0.0 { 1.0 } else { -1.0 }
}

fn cosine(error: f64, radius: f64) -> f64 {
    (error.abs() * (FRAC_PI_2 / radius)).min(FRAC_PI_2).cos()
}

fn body_power(drive: Drive, heading: f64, velocity: Vec2, cap: f64) -> Drive {
    let translation = drive.translation.rotate(-heading);
    let clamp = |power: f64, speed| {
        if power * speed >= 0.0 {
            power
        } else {
            power.abs().min(cap).copysign(power)
        }
    };
    Drive::new(
        Vec2::new(
            clamp(translation.x, velocity.x),
            clamp(translation.y, velocity.y),
        ),
        drive.turn,
    )
}
