// Derived from Pedro Pathing, copyright (c) 2026 Pedro Pathing.
// SPDX-License-Identifier: BSD-3-Clause
use crate::math::Vec2;

const SEEDS: [f64; 11] = [0., 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.];

#[derive(Clone, Debug)]
pub struct Line {
    start: Vec2,
    delta: Vec2,
    length: f64,
}

#[derive(Clone, Debug)]
pub struct Bezier {
    coefficients: Box<[Vec2]>,
    seeds: [Vec2; 11],
    lengths: Vec<(f64, f64)>,
}

#[derive(Clone, Debug)]
pub struct Compound {
    curves: Box<[(f64, Curve)]>,
    length: f64,
}

#[derive(Clone, Debug)]
pub enum Curve {
    Line(Line),
    Bezier(Box<Bezier>),
    Compound(Box<Compound>),
}

impl Curve {
    pub fn compound(curves: Vec<Self>) -> Result<Self, &'static str> {
        if curves.is_empty() || curves.iter().any(|curve| curve.length() <= 0.0) {
            return Err("compound curve requires positive-length members");
        }
        let length: f64 = curves.iter().map(Self::length).sum();
        if !length.is_finite() {
            return Err("compound length overflows");
        }
        let mut start = 0.0;
        let curves = curves
            .into_iter()
            .map(|curve| {
                let position = start;
                start += curve.length() / length;
                (position, curve)
            })
            .collect();
        Ok(Self::Compound(Box::new(Compound { curves, length })))
    }

    /// Fits a Bézier through samples at evenly spaced parameter values.
    pub fn through(points: &[Vec2]) -> Result<Self, &'static str> {
        if let [first, second] = points {
            return Self::line(*first, *second);
        }
        if !(3..=32).contains(&points.len()) || points.iter().any(|point| !point.finite()) {
            return Err("fit requires between two and 32 finite points");
        }
        let count = points.len();
        let degree = count - 1;
        let mut binomial = vec![1.0; count];
        for j in 1..count {
            binomial[j] = binomial[j - 1] * (count - j) as f64 / j as f64;
        }
        let mut matrix: Vec<Vec<f64>> = (0..count)
            .map(|i| {
                let t = i as f64 / degree as f64;
                (0..count)
                    .map(|j| binomial[j] * t.powi(j as i32) * (1.0 - t).powi((degree - j) as i32))
                    .collect()
            })
            .collect();
        let mut targets = points.to_vec();
        for column in 0..count {
            let pivot = (column..count)
                .max_by(|&a, &b| matrix[a][column].abs().total_cmp(&matrix[b][column].abs()))
                .unwrap();
            if matrix[pivot][column].abs() < f64::EPSILON {
                return Err("singular Bezier fit");
            }
            matrix.swap(pivot, column);
            targets.swap(pivot, column);
            let divisor = matrix[column][column];
            let source = targets[column] / divisor;
            targets[column] = source;
            for coefficient in &mut matrix[column][column..] {
                *coefficient /= divisor;
            }
            let (before, tail) = matrix.split_at_mut(column);
            let (pivot_row, after) = tail.split_first_mut().unwrap();
            for (row, coefficients) in (0..column)
                .chain(column + 1..count)
                .zip(before.iter_mut().chain(after))
            {
                let multiplier = coefficients[column];
                for (target, &pivot) in coefficients[column..].iter_mut().zip(&pivot_row[column..])
                {
                    *target -= multiplier * pivot;
                }
                targets[row] = targets[row] - source * multiplier;
            }
        }
        Self::bezier(&targets)
    }

    pub fn line(start: Vec2, end: Vec2) -> Result<Self, &'static str> {
        let delta = end - start;
        let length = delta.norm();
        if !start.finite() || !end.finite() || !length.is_finite() || length == 0.0 {
            return Err("line requires finite, distinct endpoints");
        }
        Ok(Self::Line(Line {
            start,
            delta,
            length,
        }))
    }

    pub fn bezier(points: &[Vec2]) -> Result<Self, &'static str> {
        let (coefficients, seeds) = prepare_bezier_projection(points)?;
        let mut curve = Bezier {
            coefficients,
            seeds,
            lengths: vec![(0., 0.)],
        };
        curve.subdivide((0., curve.seeds[0]), (1., curve.seeds[10]), 0);
        if !curve.lengths.last().unwrap().1.is_finite() {
            return Err("Bezier length overflows");
        }
        Ok(Self::Bezier(Box::new(curve)))
    }

    pub fn point(&self, t: f64) -> Vec2 {
        match self {
            Self::Line(line) => line.start + line.delta * t,
            Self::Bezier(curve) => curve.evaluate(t, 0),
            Self::Compound(curve) => {
                let (member, local) = curve.local(t);
                member.point(local)
            }
        }
    }

    pub fn derivative(&self, t: f64) -> Vec2 {
        match self {
            Self::Line(line) => line.delta,
            Self::Bezier(curve) => curve.evaluate(t, 1),
            Self::Compound(curve) => {
                let (member, local) = curve.local(t);
                member.derivative(local)
            }
        }
    }

    pub fn tangent(&self, t: f64) -> Vec2 {
        self.derivative(t).unit()
    }

    pub fn curvature(&self, t: f64) -> f64 {
        if let Self::Compound(curve) = self {
            let (member, local) = curve.local(t);
            return member.curvature(local);
        }
        if let Self::Bezier(curve) = self {
            let derivative = curve.evaluate(t, 1);
            let speed = derivative.norm();
            if speed >= 1e-9 {
                return derivative.det(curve.evaluate(t, 2)) / speed / speed / speed;
            }
        }
        0.
    }

    pub fn closest(&self, point: Vec2, guess: f64) -> f64 {
        match self {
            Self::Line(line) => {
                (line.delta.dot(point - line.start) / line.length.powi(2)).clamp(0., 1.)
            }
            Self::Bezier(curve) => curve.closest(point, guess),
            Self::Compound(curve) => curve.closest(point, guess),
        }
    }

    pub fn length(&self) -> f64 {
        match self {
            Self::Line(line) => line.length,
            Self::Bezier(curve) => curve.lengths.last().unwrap().1,
            Self::Compound(curve) => curve.length,
        }
    }

    pub fn completion(&self, t: f64) -> f64 {
        match self {
            Self::Line(_) => t,
            Self::Compound(curve) => {
                let t = t.clamp(0.0, 1.0);
                let (member, local) = curve.local(t);
                t + (member.completion(local) - local) * (member.length() / curve.length)
            }
            Self::Bezier(curve) => {
                let length = self.length();
                if length == 0.0 {
                    0.0
                } else {
                    (interpolate(&curve.lengths, t, false) / length).clamp(0., 1.)
                }
            }
        }
    }

    pub fn parameter(&self, completion: f64) -> f64 {
        match self {
            Self::Line(_) => completion,
            Self::Bezier(curve) => interpolate(&curve.lengths, completion * self.length(), true),
            Self::Compound(curve) => {
                if completion <= 0.0 {
                    return 0.0;
                }
                if completion >= 1.0 {
                    return 1.0;
                }
                let mut remaining = completion * curve.length;
                for (start, member) in &curve.curves {
                    let length = member.length();
                    if remaining <= length {
                        return start
                            + member.parameter(remaining / length) * length / curve.length;
                    }
                    remaining -= length;
                }
                1.0
            }
        }
    }

    pub fn remaining(&self, t: f64) -> f64 {
        (1.0 - self.completion(t)) * self.length()
    }
}

impl Compound {
    fn index(&self, t: f64) -> usize {
        self.curves
            .partition_point(|(start, _)| *start <= t)
            .saturating_sub(1)
    }

    fn local(&self, t: f64) -> (&Curve, f64) {
        let (start, curve) = &self.curves[self.index(t)];
        (curve, (t - start) / curve.length() * self.length)
    }

    fn closest(&self, point: Vec2, guess: f64) -> f64 {
        let guess_index = self.index(guess);
        let mut best_distance = f64::INFINITY;
        let mut best = 0.0;
        for (index, (start, curve)) in self.curves.iter().enumerate() {
            let length = curve.length();
            let seed = if index == guess_index {
                (guess - start) / length * self.length
            } else {
                0.5
            };
            let parameter = curve.closest(point, seed);
            let distance = (curve.point(parameter) - point).norm();
            if distance < best_distance {
                best_distance = distance;
                best = start + parameter * length / self.length;
            }
        }
        best
    }
}

impl Bezier {
    pub fn projection_data(&self) -> (&[Vec2], &[Vec2; 11]) {
        (&self.coefficients, &self.seeds)
    }

    fn evaluate(&self, t: f64, derivative: usize) -> Vec2 {
        evaluate_polynomial(&self.coefficients, t, derivative)
    }

    fn closest(&self, point: Vec2, guess: f64) -> f64 {
        closest_bezier(&self.coefficients, &self.seeds, point, guess)
    }
}

/// Prepares the immutable geometry needed for closest-point queries without an arc-length table.
pub fn prepare_bezier_projection(points: &[Vec2]) -> Result<(Box<[Vec2]>, [Vec2; 11]), &'static str> {
    if points.len() < 3 || points.iter().any(|point| !point.finite()) {
        return Err("Bezier requires three or more finite points");
    }
    let degree = points.len() - 1;
    let mut row = vec![0.0; points.len()];
    let mut degree_row = row.clone();
    degree_row[0] = 1.0;
    for order in 1..=degree {
        pascal_step(&mut degree_row, order);
    }
    row[0] = 1.0;
    let mut coefficients = Vec::with_capacity(points.len());
    for (order, basis) in degree_row.into_iter().enumerate() {
        if order != 0 {
            pascal_step(&mut row, order);
        }
        let coefficient = points
            .iter()
            .zip(&row)
            .take(order + 1)
            .fold(Vec2::ZERO, |sum, (point, entry)| {
                sum + *point * (entry * basis)
            });
        coefficients.push(coefficient);
    }
    if coefficients.iter().any(|value| !value.finite()) {
        return Err("Bezier coefficients overflow");
    }
    let seeds = SEEDS.map(|t| evaluate_polynomial(&coefficients, t, 0));
    if seeds.iter().any(|point| !point.finite()) {
        return Err("Bezier projection seeds overflow");
    }
    Ok((coefficients.into_boxed_slice(), seeds))
}

fn evaluate_polynomial(coefficients: &[Vec2], t: f64, derivative: usize) -> Vec2 {
    let mut t_power = 1.0;
    coefficients.iter().enumerate().skip(derivative).fold(
        Vec2::ZERO,
        |value, (power, coefficient)| {
            let multiplier = match derivative {
                0 => 1.0,
                1 => power as f64,
                _ => (power * (power - 1)) as f64,
            };
            let term = *coefficient * (t_power * multiplier);
            t_power *= t;
            value + term
        },
    )
}

impl Bezier {
    fn subdivide(&mut self, start: (f64, Vec2), end: (f64, Vec2), depth: u8) {
        let middle = (start.0 + end.0) * 0.5;
        let point = self.evaluate(middle, 0);
        let chord = (end.1 - start.1).norm();
        let left = (point - start.1).norm();
        let split = left + (end.1 - point).norm();
        if (split - chord).abs() < 1e-5 || depth == 15 {
            let previous = self.lengths.last().unwrap().1;
            self.lengths.push((middle, previous + left));
            self.lengths.push((end.0, previous + split));
        } else {
            self.subdivide(start, (middle, point), depth + 1);
            self.subdivide((middle, point), end, depth + 1);
        }
    }
}

/// Projects using immutable coefficients and the same cached seed order as `Curve::closest`.
pub fn closest_bezier(coefficients: &[Vec2], seeds: &[Vec2; 11], point: Vec2, guess: f64) -> f64 {
    let mut best = 0.0;
    let mut distance = 1e9;
    let mut previous = seeds[0];
    for (t, candidate) in SEEDS.into_iter().zip(seeds.iter().copied()).chain(std::iter::once((
        guess,
        evaluate_polynomial(coefficients, guess, 0),
    ))) {
        let difference = candidate - point;
        let squared = difference.dot(difference);
        if squared < distance {
            distance = squared;
            best = t;
            previous = candidate;
        }
    }
    for _ in 0..10 {
        let derivative = evaluate_polynomial(coefficients, best, 1);
        let second = evaluate_polynomial(coefficients, best, 2);
        let displacement = previous - point;
        let gradient = 2.0 * displacement.dot(derivative);
        let hessian = 2.0
            * (displacement.dot(second)
                + derivative.x * derivative.x
                + derivative.y * derivative.y);
        best = (best - gradient / (hessian + 1e-9)).clamp(0., 1.);
        let next = evaluate_polynomial(coefficients, best, 0);
        if (next - previous).norm() < 0.1 {
            break;
        }
        previous = next;
    }
    best
}

fn pascal_step(row: &mut [f64], order: usize) {
    for index in (1..=order).rev() {
        row[index] -= row[index - 1];
    }
}

fn interpolate(table: &[(f64, f64)], value: f64, inverse: bool) -> f64 {
    let entry = |(t, distance)| {
        if inverse {
            (distance, t)
        } else {
            (t, distance)
        }
    };
    let upper = table.partition_point(|row| entry(*row).0 <= value);
    let (x1, y1) = entry(table[upper.min(table.len() - 1)]);
    if upper == 0 || upper == table.len() {
        return y1;
    }
    let (x0, y0) = entry(table[upper - 1]);
    y0 + (y1 - y0) * ((value - x0) / (x1 - x0))
}
