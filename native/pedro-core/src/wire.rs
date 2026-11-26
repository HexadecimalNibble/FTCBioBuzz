use crate::{
    controller::Gains,
    follower::Config,
    geometry::Curve,
    math::Vec2,
    path::{Heading, Path, Segment},
};

/// Decode the TeamCode Foresight tuning profile, in inches and radians.
pub fn decode_config(profile: &[f64]) -> Option<Config> {
    if profile.is_empty() {
        return Some(Config::default());
    }
    let mut sections = profile.as_chunks::<5>().0.iter();
    if profile.len() != 40 {
        return None;
    }
    let gains = |&[p, i, d, target, static_target]: &[f64; 5]| Gains {
        p,
        i,
        d,
        target,
        static_target,
    };
    let heading = gains(sections.next()?);
    let forward = gains(sections.next()?);
    let strafe = gains(sections.next()?);
    let brake = gains(sections.next()?);
    let coast = gains(sections.next()?);
    let &[
        max_forward,
        max_strafe,
        decel_forward,
        decel_strafe,
        heading_static,
    ] = sections.next()?;
    let &[xx, xy, yx, yy, angular_linear] = sections.next()?;
    let &[qxx, qxy, qyx, qyy, angular_quadratic] = sections.next()?;
    Some(Config {
        heading,
        forward,
        strafe,
        brake,
        coast,
        heading_static,
        maximum_velocity: Vec2::new(max_forward, max_strafe),
        natural_deceleration: Vec2::new(decel_forward, decel_strafe),
        brake_linear: [Vec2::new(xx, xy), Vec2::new(yx, yy)],
        brake_quadratic: [Vec2::new(qxx, qxy), Vec2::new(qyx, qyy)],
        brake_heading: Vec2::new(angular_linear, angular_quadratic),
        ..Config::default()
    })
}
pub fn decode_path(mut data: &[f64]) -> Option<Path> {
    let mut segments = Vec::new();
    while !data.is_empty() {
        let count = *data.first()?;
        if count.fract() != 0.0 || !(2.0..=32.0).contains(&count) {
            return None;
        }
        let size = count as usize * 2 + 4;
        let (row, tail) = data.split_at_checked(size)?;
        data = tail;
        let points: Vec<_> = row[4..]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|xy| Vec2::new(xy[0], xy[1]))
            .collect();
        let curve = if points.len() == 2 {
            Curve::line(points[0], points[1])
        } else {
            Curve::bezier(&points)
        }
        .ok()?;
        let heading = match row[1] {
            0.0 => Heading::Constant(row[2]),
            1.0 => Heading::Tangent,
            2.0 | 3.0 => Heading::Linear {
                start: row[2],
                end: row[3],
                long: row[1] == 3.0,
            },
            4.0 => Heading::Facing(Vec2::new(row[2], row[3])),
            _ => return None,
        };
        segments.push(Segment::new(curve, heading).ok()?);
    }
    Path::new(segments).ok()
}
