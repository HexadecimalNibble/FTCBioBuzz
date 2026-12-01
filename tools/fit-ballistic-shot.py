"""Fit simulator launch settings from stationary footage and check independent shots."""

import argparse
import csv
import math
import os
import statistics
from bisect import bisect_left
from dataclasses import dataclass

GRAVITY = 9.80665 / 0.0254
STATIONARY_AXES = ("forward_inches",)
MOVING_AXES = ("field_x_inches", "field_y_inches")
TRACE_FEEDBACK = ("flywheel_rpm", "turret_bearing_degrees", "field_vx_inches_per_second",
                  "field_vy_inches_per_second", "chassis_omega_radians_per_second")


@dataclass(frozen=True)
class Sample:
    time: float
    horizontal: tuple
    height: float


@dataclass(frozen=True)
class MovingRelease:
    rpm: float
    bearing: float
    chassis_velocity: tuple
    pivot_offset: tuple


@dataclass(frozen=True)
class Trajectory:
    origin: float
    release_height: float
    horizontal_speed: float
    vertical_speed: float

    def entry_time(self, opening_height, speed_scale):
        vertical_speed = self.vertical_speed * speed_scale
        impact_speed_squared = vertical_speed**2 + 2 * GRAVITY * (self.release_height - opening_height)
        if impact_speed_squared <= 0:
            return None
        time = (vertical_speed + math.sqrt(impact_speed_squared)) / GRAVITY
        return time if time > 0 else None


def read_samples(path, horizontal_axes=STATIONARY_AXES):
    columns = ("time_seconds", *horizontal_axes, "height_inches")
    samples = []
    with open(path, newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        if not set(columns).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path}: expected columns {', '.join(columns)}")
        for line, row in enumerate(reader, 2):
            values = tuple(float(row[column]) for column in columns)
            sample = Sample(values[0], values[1:-1], values[-1])
            if not all(map(math.isfinite, values)) or sample.height < 0:
                raise ValueError(f"{path}:{line}: expected finite positions on or above the field")
            if not samples and sample.time != 0:
                raise ValueError(f"{path}:{line}: the release frame must have time zero")
            if samples and sample.time <= samples[-1].time:
                raise ValueError(f"{path}:{line}: sample times must increase")
            samples.append(sample)
    return samples


def trace_feedback_at(path, release_time, max_gap):
    times, rows = [], []
    columns = ("time_seconds", "pose_usable", *TRACE_FEEDBACK)
    with open(path, newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        if not set(columns).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path}: expected trace columns {', '.join(columns)}")
        for line, row in enumerate(reader, 2):
            try:
                time = float(row["time_seconds"])
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{line}: trace time is missing or invalid.") from error
            if not math.isfinite(time) or time < 0 or (times and time <= times[-1]):
                raise ValueError(f"{path}:{line}: trace times must be finite, nonnegative, and strictly increasing.")
            times.append(time)
            rows.append((line, row))

    def feedback(index):
        line, row = rows[index]
        if row["pose_usable"] != "1":
            raise ValueError(f"{path}:{line}: release sample has no usable pose.")
        try:
            values = tuple(float(row[column]) for column in TRACE_FEEDBACK)
        except (TypeError, ValueError) as error:
            raise ValueError(f"{path}:{line}: release sample is missing usable flywheel or aiming feedback.") from error
        if values[0] <= 0 or not all(map(math.isfinite, values)):
            raise ValueError(f"{path}:{line}: release sample requires finite feedback and positive RPM.")
        return values

    after = bisect_left(times, release_time)
    if after < len(times) and times[after] == release_time:
        return feedback(after), 0.0
    if after == 0 or after == len(times):
        raise ValueError("The release time is outside the Teleop trace. Extrapolation is unavailable.")
    before = after - 1
    gap = times[after] - times[before]
    if gap > max_gap:
        raise ValueError(f"The release sample gap ({gap:.6g} s) exceeds --max-trace-gap ({max_gap:.6g} s).")
    fraction = (release_time - times[before]) / gap
    rpm, bearing, *velocity = feedback(before)
    next_rpm, next_bearing, *next_velocity = feedback(after)
    # Bearings in the CSV wrap at ±180 degrees.
    bearing += fraction * math.remainder(next_bearing - bearing, 360)
    return (rpm + fraction * (next_rpm - rpm), bearing,
            *(a + fraction * (b - a) for a, b in zip(velocity, next_velocity))), gap


def resolve_moving_release(args):
    manual = (args.moving_rpm, args.moving_bearing, args.moving_chassis_velocity)
    trace = (args.moving_trace, args.moving_release_time, args.max_trace_gap)
    if not args.check_moving:
        if any(value is not None for value in (*manual, *trace, args.moving_pivot_offset)):
            raise ValueError("Moving release inputs require --check-moving.")
        return None, None
    if args.moving_pivot_offset is None:
        raise ValueError("--check-moving requires the measured --moving-pivot-offset.")

    trace_gap = None
    if any(value is not None for value in trace):
        if any(value is not None for value in manual):
            raise ValueError("Specify either a Teleop trace or manual RPM, bearing, and chassis velocity.")
        if any(value is None for value in trace):
            raise ValueError("Trace mode requires --moving-trace, --moving-release-time, and --max-trace-gap.")
        if (not all(map(math.isfinite, trace[1:])) or args.moving_release_time < 0 or args.max_trace_gap <= 0):
            raise ValueError("Trace release time must be nonnegative and the maximum gap positive. Both must be finite.")
        values, trace_gap = trace_feedback_at(*trace)
        rpm, bearing, *velocity = values
    else:
        if any(value is None for value in manual):
            raise ValueError("--check-moving requires RPM, bearing, and chassis velocity or a Teleop trace.")
        rpm, bearing, velocity = manual
    if rpm <= 0 or not all(map(math.isfinite, (rpm, bearing, *velocity, *args.moving_pivot_offset))):
        raise ValueError("Moving release inputs must be finite and RPM positive.")
    return MovingRelease(rpm, bearing, tuple(velocity), tuple(args.moving_pivot_offset)), trace_gap


def fit_line(times, values):
    mean_time = statistics.fmean(times)
    mean_value = statistics.fmean(values)
    time_variance = math.fsum((time - mean_time)**2 for time in times)
    if time_variance == 0:
        raise ValueError("Sample times are too close together to estimate a launch speed.")
    slope = math.fsum((time - mean_time) * (value - mean_value)
                      for time, value in zip(times, values)) / time_variance
    return mean_value - slope * mean_time, slope


def fit(samples):
    times = [sample.time for sample in samples]
    origin, horizontal_speed = fit_line(times, [sample.horizontal[0] for sample in samples])
    # Removing the known gravity term makes the remaining vertical fit linear.
    height, vertical_speed = fit_line(times, [sample.height + GRAVITY * sample.time**2 / 2 for sample in samples])
    if not all(map(math.isfinite, (origin, height, horizontal_speed, vertical_speed))) or height <= 0 or horizontal_speed <= 0:
        raise ValueError("The fit must have a positive release height and forward speed.")
    return Trajectory(origin, height, horizontal_speed, vertical_speed)


def horizontal_at(time, origin, velocity):
    return tuple(position + speed * time for position, speed in zip(origin, velocity))


def compare(trajectory, samples, origin, horizontal_velocity, speed_scale):
    errors = []
    for sample in samples:
        horizontal = horizontal_at(sample.time, origin, horizontal_velocity)
        height = (trajectory.release_height + trajectory.vertical_speed * speed_scale * sample.time
                  - GRAVITY * sample.time**2 / 2)
        errors.append(math.dist((*horizontal, height), (*sample.horizontal, sample.height)))
    return math.sqrt(statistics.fmean(error**2 for error in errors)), max(errors)


def moving_ball_velocity(trajectory, release, speed_scale):
    vx, vy, omega = release.chassis_velocity
    dx, dy = release.pivot_offset
    bearing = math.radians(release.bearing)
    launch_speed = trajectory.horizontal_speed * speed_scale
    # The pivot inherits chassis translation and tangential velocity from the turn.
    return (vx - omega * dy + launch_speed * math.cos(bearing),
            vy + omega * dx + launch_speed * math.sin(bearing))


def observed_crossing(samples, opening_height):
    for before, after in zip(samples, samples[1:]):
        if before.height >= opening_height >= after.height and before.height > after.height:
            fraction = (before.height - opening_height) / (before.height - after.height)
            time = before.time + fraction * (after.time - before.time)
            horizontal = tuple(a + fraction * (b - a) for a, b in zip(before.horizontal, after.horizontal))
            return time, horizontal
    return None


def report_moving_crossings(samples, opening_height, entry, origin, velocity):
    if entry is not None:
        predicted = horizontal_at(entry, origin, velocity)
        print(f"Descending crossing | {entry:.3f} s | field x={predicted[0]:.3f} in, y={predicted[1]:.3f} in")
    observed = observed_crossing(samples, opening_height)
    if observed is None:
        print("No descending crossing was captured in the validation frames.")
        return
    time, (x, y) = observed
    print(f"Observed crossing | {time:.3f} s | field x={x:.3f} in, y={y:.3f} in")
    if entry is not None:
        print(f"Crossing error | {math.dist(predicted, (x, y)):.3f} in horizontally | {abs(entry - time) * 1000:.3f} ms")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shot_csv")
    check = parser.add_mutually_exclusive_group()
    check.add_argument("--check", help="Independent stationary shot at the same RPM and launch setting")
    check.add_argument("--check-moving", help="Independent moving shot with positions in field coordinates")
    parser.add_argument("--moving-rpm", type=float, help="Flywheel RPM at the moving release")
    parser.add_argument("--moving-bearing", type=float, help="Launch bearing in degrees counterclockwise from field +X")
    parser.add_argument("--moving-chassis-velocity", nargs=3, type=float, metavar=("VX", "VY", "OMEGA"),
                        help="Chassis-center field velocity at release in inches/second and radians/second")
    parser.add_argument("--moving-pivot-offset", nargs=2, type=float, metavar=("DX", "DY"),
                        help="Field-frame vector from chassis center to turret pivot at release, in inches")
    parser.add_argument("--moving-trace", help="Biobuzz Teleop MovingShot CSV for the independent shot")
    parser.add_argument("--moving-release-time", type=float, help="Filmed release on the Teleop trace clock in seconds")
    parser.add_argument("--max-trace-gap", type=float, help="Largest allowed gap between release samples in seconds")
    parser.add_argument("--rpm", required=True, type=float, help="Flywheel RPM at release")
    parser.add_argument("--opening-height", required=True, type=float, help="Cell opening height in inches")
    parser.add_argument("--max-rmse", required=True, type=float, help="Maximum validation position RMSE in inches")
    parser.add_argument("--max-error", required=True, type=float, help="Maximum validation position error in inches")
    args = parser.parse_args()

    if not all(math.isfinite(value) and value > 0 for value in (args.rpm, args.opening_height)):
        parser.error("RPM and opening height must be positive and finite.")
    if not all(math.isfinite(value) and value >= 0 for value in (args.max_rmse, args.max_error)):
        parser.error("Validation limits must be finite and nonnegative.")

    try:
        release, trace_gap = resolve_moving_release(args)
        samples = read_samples(args.shot_csv)
        if len(samples) < 6:
            raise ValueError("Provide at least six in-flight frames, including the release frame.")
        check_path = args.check_moving or args.check
        if check_path:
            if os.path.samefile(args.shot_csv, check_path):
                raise ValueError("Use a different shot for independent validation.")
            held_out = read_samples(check_path, MOVING_AXES if args.check_moving else STATIONARY_AXES)
            if len(held_out) < 3:
                raise ValueError("Provide at least three frames for the independent shot, including release.")
            trajectory = fit(samples)
            origin = held_out[0].horizontal
            label = "Independent moving shot" if args.check_moving else "Independent shot"
        else:
            fit_count = len(samples) - len(samples) // 3
            trajectory = fit(samples[:fit_count])
            held_out = samples[fit_count:]
            origin = (trajectory.origin,)
            label = "Withheld frames"
        speed_scale = release.rpm / args.rpm if release else 1.0
        horizontal_velocity = (moving_ball_velocity(trajectory, release, speed_scale)
                               if release else (trajectory.horizontal_speed,))
        if speed_scale <= 0 or not all(map(math.isfinite, (speed_scale, *horizontal_velocity))):
            raise ValueError("The predicted release velocity is outside the numeric range.")
        rmse, peak = compare(trajectory, held_out, origin, horizontal_velocity, speed_scale)
        if not (math.isfinite(rmse) and math.isfinite(peak)):
            raise ValueError("Validation errors exceed the numeric range.")
        entry = trajectory.entry_time(args.opening_height, speed_scale)
    except (OSError, TypeError, ValueError, OverflowError) as error:
        parser.error(str(error))

    if trace_gap is not None:
        print(f"Teleop feedback | release {args.moving_release_time:.6f} s | sample gap {trace_gap * 1000:.3f} ms"
              f" | RPM {release.rpm:.1f} | bearing {release.bearing:.3f} deg")
    print(f"{label} | {len(held_out)} samples | position RMSE {rmse:.3f} in | peak {peak:.3f} in")
    failed = rmse > args.max_rmse or peak > args.max_error
    if failed and not args.check_moving:
        return 1

    if entry is None:
        print("The fitted shot has no descending crossing of the opening height.")
    elif not args.check_moving:
        print(f"Descending crossing | {entry:.3f} s | {entry * trajectory.horizontal_speed:.3f} in from release")
    if args.check_moving:
        report_moving_crossings(held_out, args.opening_height, entry, origin, horizontal_velocity)
    if entry is not None and not held_out[0].time <= entry <= held_out[-1].time:
        print("The predicted crossing lies outside the validation time range.")
    if failed:
        return 1
    elevation = math.degrees(math.atan2(trajectory.vertical_speed, trajectory.horizontal_speed))
    setting = (trajectory.release_height, elevation, trajectory.horizontal_speed, args.rpm, args.opening_height)
    print("-PsimBallisticShot=" + ",".join(f"{value:.9g}" for value in setting))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
