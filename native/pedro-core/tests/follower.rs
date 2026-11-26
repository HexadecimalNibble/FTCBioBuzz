use pedro_core::{
    drive::Drive,
    follower::{Action, Config, Follower, Mode},
    geometry::Curve,
    math::{Motion, Pose, Vec2},
    path::{Heading, Path, Segment},
};
use std::sync::Arc;

fn path(kind: usize) -> Arc<Path> {
    let p = Vec2::new;
    let curve = if kind == 0 {
        Curve::line(p(0.0, 0.0), p(20.0, 0.0))
    } else {
        Curve::bezier(&[p(0.0, 0.0), p(8.0, 8.0), p(14.0, -5.0), p(20.0, 0.0)])
    }
    .unwrap();
    let mut segments =
        vec![Segment::new(curve, Heading::Constant(if kind == 0 { 0.0 } else { 0.3 })).unwrap()];
    if kind == 2 {
        let second = Curve::line(p(20.0, 0.0), p(30.0, 10.0)).unwrap();
        segments.push(Segment::new(second, Heading::Constant(0.8)).unwrap());
    }
    Arc::new(Path::new(segments).unwrap())
}

#[test]
fn compares_drive_and_transitions_with_pedro_3_0_2() {
    let trace = include_str!("fixtures/pedro-3.0.2.csv");
    let mut follower = Follower::new(Config::default()).unwrap();
    for (row, line) in trace.lines().skip(1).enumerate() {
        let fields: Vec<_> = line.split(',').collect();
        let number = |i: usize| fields[i].parse::<f64>().unwrap();
        let tick = number(1);
        if tick == 0.0 {
            follower = Follower::new(Config::default()).unwrap();
            follower.follow(path(number(0) as usize), 0.0);
        }
        let motion = Motion {
            pose: Pose::new(Vec2::new(number(2), number(3)), number(4)),
            field_velocity: Vec2::new(number(5), number(6)),
            angular_velocity: number(7),
        };
        let output = follower.tick(motion, tick * 0.005);
        let (action, power) = match output.action {
            Action::Stop => (0, Drive::ZERO),
            Action::Keep => (1, Drive::ZERO),
            Action::Drive(drive) => (2, drive),
        };
        let mode = match output.mode {
            Mode::Idle => "IDLE",
            Mode::Manual => "MANUAL",
            Mode::Follow => "FOLLOW",
            Mode::Hold => "HOLD",
        };
        assert_eq!(action, number(8) as i32, "action at trace row {row}");
        assert_eq!(mode, fields[9], "mode at trace row {row}");
        for (component, (actual, expected)) in [
            output.closest_t,
            power.translation.x,
            power.translation.y,
            power.turn,
        ]
        .into_iter()
        .zip((10..14).map(number))
        .enumerate()
        {
            assert!(
                (actual - expected).abs() <= 1e-6,
                "trace row {row} component {component}: {actual} vs {expected}"
            );
        }
    }
}

#[test]
fn invalid_measurement_aborts_a_running_path() {
    let mut follower = Follower::new(Config::default()).unwrap();
    follower.follow(path(0), 0.0);
    let invalid = Motion {
        angular_velocity: f64::NAN,
        ..Motion::default()
    };
    assert_eq!(follower.tick(invalid, 0.005).action, Action::Stop);
    assert_eq!(follower.tick(Motion::default(), 0.01).mode, Mode::Idle);
}

#[test]
#[ignore = "host timing experiment; run the release profile"]
fn host_replay_benchmark() {
    use std::{hint::black_box, time::Instant};
    let mut cases = [Vec::new(), Vec::new(), Vec::new()];
    for line in include_str!("fixtures/pedro-3.0.2.csv").lines().skip(1) {
        let row: Vec<_> = line
            .split(',')
            .take(8)
            .map(|field| field.parse::<f64>().unwrap())
            .collect();
        let motion = Motion {
            pose: Pose::new(Vec2::new(row[2], row[3]), row[4]),
            field_velocity: Vec2::new(row[5], row[6]),
            angular_velocity: row[7],
        };
        cases[row[0] as usize].push(motion);
    }
    let mut checksum = 0.0;
    for (kind, samples) in cases.iter().enumerate() {
        let path = path(kind);
        let mut durations = Vec::with_capacity(samples.len() * 400);
        for run in 0..1400 {
            let mut follower = Follower::new(Config::default()).unwrap();
            follower.follow(path.clone(), 0.0);
            for (tick, &motion) in samples.iter().enumerate() {
                let start = Instant::now();
                let output = black_box(follower.tick(black_box(motion), (tick + 1) as f64 * 0.005));
                if run >= 1000 {
                    durations.push(start.elapsed().as_nanos());
                }
                checksum += match output.action {
                    Action::Keep => 1.0,
                    Action::Stop => 0.0,
                    Action::Drive(drive) => {
                        2.0 + drive.translation.x + drive.translation.y + drive.turn
                    }
                };
            }
        }
        durations.sort_unstable();
        let count = durations.len();
        println!(
            "rust case={kind} n={count} p50_ns={} p95_ns={} p99_ns={}",
            durations[count * 50 / 100],
            durations[count * 95 / 100],
            durations[count * 99 / 100]
        );
    }
    println!("rust checksum={checksum:.9}");
}
