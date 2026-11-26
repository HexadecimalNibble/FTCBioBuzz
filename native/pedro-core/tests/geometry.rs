use pedro_core::{geometry::Curve, math::Vec2};

#[test]
fn straight_projection_and_endpoints() {
    let line = Curve::line(Vec2::ZERO, Vec2::new(4.0, 0.0)).unwrap();
    assert_eq!(line.closest(Vec2::new(3.0, -2.0), 0.0), 0.75);
    assert_eq!(line.closest(Vec2::new(8.0, 1.0), 0.0), 1.0);
    assert_eq!(line.remaining(0.25), 3.0);
    assert!(Curve::line(Vec2::ZERO, Vec2::ZERO).is_err());
}

#[test]
fn stable_midpoint_subdivision_accepts_a_bent_curve_as_the_chord() {
    let curve = Curve::bezier(&[
        Vec2::ZERO,
        Vec2::new(1.0, 2.0),
        Vec2::new(2.0, -2.0),
        Vec2::new(3.0, 0.0),
    ])
    .unwrap();
    assert_eq!(curve.length(), 3.0);
    assert_eq!(curve.completion(0.25), 0.25);
    assert_eq!(curve.parameter(0.25), 0.25);
    assert_eq!(curve.point(0.25), Vec2::new(0.75, 0.5625));
}

#[test]
fn earlier_seed_wins_at_a_shared_endpoint() {
    let curve = Curve::bezier(&[
        Vec2::ZERO,
        Vec2::new(1.0, 2.0),
        Vec2::new(2.0, -2.0),
        Vec2::ZERO,
    ])
    .unwrap();
    assert_eq!(curve.closest(Vec2::ZERO, 1.0), 0.0);
}

#[test]
fn compound_exact_join_uses_the_incoming_curve() {
    let first = Curve::line(Vec2::ZERO, Vec2::new(1.0, 0.0)).unwrap();
    let second = Curve::line(Vec2::new(1.0, 0.0), Vec2::new(1.0, 3.0)).unwrap();
    let compound = Curve::compound(vec![first, second]).unwrap();
    assert_eq!(compound.length(), 4.0);
    assert_eq!(compound.tangent(0.25), Vec2::new(0.0, 1.0));
    assert_eq!(compound.parameter(0.25), 0.25);
    assert_eq!(compound.closest(Vec2::new(1.5, 2.0), 0.0), 0.75);
}

#[test]
fn through_points_are_recovered_at_even_parameters() {
    let points = [
        Vec2::ZERO,
        Vec2::new(9.0, -3.0),
        Vec2::new(15.0, 32.0),
        Vec2::new(29.0, 2.0),
    ];
    let curve = Curve::through(&points).unwrap();
    for (index, point) in points.into_iter().enumerate() {
        assert!((curve.point(index as f64 / 3.0) - point).norm() < 1e-9);
    }
}
