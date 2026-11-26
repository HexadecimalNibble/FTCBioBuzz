// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::{
    geometry::Curve,
    math::{Pose, Vec2, signed, wrap},
};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Debug)]
pub enum Heading {
    Constant(f64),
    Tangent,
    Facing(Vec2),
    Linear { start: f64, end: f64, long: bool },
    Reverse(Box<Self>),
    Piecewise(Box<[(f64, Self)]>),
}

impl Heading {
    fn evaluate(&self, curve: &Curve, t: f64, progress: f64) -> f64 {
        match self {
            Self::Constant(angle) => wrap(*angle),
            Self::Tangent => curve.tangent(t).angle(),
            Self::Facing(target) => (*target - curve.point(t)).angle(),
            Self::Linear { start, end, long } => {
                let mut delta = signed(wrap(*end) - wrap(*start));
                if *long {
                    let direction = if wrap(end - start) <= PI { 1.0 } else { -1.0 };
                    delta = -direction * (TAU - delta.abs());
                }
                wrap(start + delta * progress)
            }
            Self::Reverse(base) => wrap(base.evaluate(curve, t, progress) + PI),
            Self::Piecewise(intervals) => {
                let index = intervals.partition_point(|(end, _)| *end < progress);
                let (end, policy) = &intervals[index.min(intervals.len() - 1)];
                let start = if index == 0 {
                    0.0
                } else {
                    intervals[index - 1].0
                };
                policy.evaluate(curve, t, (progress - start) / (end - start))
            }
        }
    }

    fn valid(&self) -> bool {
        match self {
            Self::Constant(angle) => angle.is_finite(),
            Self::Tangent => true,
            Self::Facing(target) => target.finite(),
            Self::Linear { start, end, .. } => start.is_finite() && end.is_finite(),
            Self::Reverse(base) => base.valid(),
            Self::Piecewise(intervals) => {
                let mut previous = 0.0;
                intervals.last().is_some_and(|(end, _)| *end == 1.0)
                    && intervals.iter().all(|(end, policy)| {
                        let valid = *end > previous && policy.valid();
                        previous = *end;
                        valid
                    })
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Segment {
    pub curve: Curve,
    heading: Heading,
}

impl Segment {
    pub fn new(curve: Curve, heading: Heading) -> Result<Self, &'static str> {
        if !heading.valid() {
            return Err("invalid heading policy");
        }
        Ok(Self { curve, heading })
    }

    pub fn heading(&self, t: f64) -> f64 {
        self.heading
            .evaluate(&self.curve, t, self.curve.completion(t).clamp(0.0, 1.0))
    }

    pub fn end(&self) -> Pose {
        Pose::new(self.curve.point(1.0), self.heading(1.0))
    }
}

#[derive(Clone, Debug)]
pub struct Path(Box<[Segment]>);

impl Path {
    pub fn new(segments: Vec<Segment>) -> Result<Self, &'static str> {
        if segments.is_empty() {
            return Err("path requires a segment");
        }
        Ok(Self(segments.into_boxed_slice()))
    }

    pub fn segments(&self) -> &[Segment] {
        &self.0
    }

    pub fn end(&self) -> Pose {
        self.0.last().unwrap().end()
    }
}
