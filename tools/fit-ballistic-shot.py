"""Fit simulator launch settings from stationary, side-on shot footage."""

import argparse
import csv
import math
import os
import statistics
from dataclasses import dataclass

GRAVITY = 9.80665 / 0.0254
SAMPLE_COLUMNS = ("time_seconds", "forward_inches", "height_inches")


@dataclass(frozen=True)
class Sample:
    time: float
    forward: float
    height: float


@dataclass(frozen=True)
class Trajectory:
    origin: float
    release_height: float
    horizontal_speed: float
    vertical_speed: float

    def entry_time(self, opening_height):
        impact_speed_squared = self.vertical_speed**2 + 2 * GRAVITY * (self.release_height - opening_height)
        if impact_speed_squared <= 0:
            return None
        time = (self.vertical_speed + math.sqrt(impact_speed_squared)) / GRAVITY
        return time if time > 0 else None


def read_samples(path):
    samples = []
    with open(path, newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        if not set(SAMPLE_COLUMNS).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path}: expected columns {', '.join(SAMPLE_COLUMNS)}")
        for line, row in enumerate(reader, 2):
            sample = Sample(*(float(row[column]) for column in SAMPLE_COLUMNS))
            if not all(map(math.isfinite, (sample.time, sample.forward, sample.height))) or sample.height < 0:
                raise ValueError(f"{path}:{line}: expected finite positions on or above the field")
            if not samples and sample.time != 0:
                raise ValueError(f"{path}:{line}: the release frame must have time zero")
            if samples and sample.time <= samples[-1].time:
                raise ValueError(f"{path}:{line}: sample times must increase")
            samples.append(sample)
    return samples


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
    origin, horizontal_speed = fit_line(times, [sample.forward for sample in samples])
    # Removing the known gravity term makes the remaining vertical fit linear.
    height, vertical_speed = fit_line(times, [sample.height + GRAVITY * sample.time**2 / 2 for sample in samples])
    if not all(map(math.isfinite, (origin, height, horizontal_speed, vertical_speed))) or height <= 0 or horizontal_speed <= 0:
        raise ValueError("The fit must have a positive release height and forward speed.")
    return Trajectory(origin, height, horizontal_speed, vertical_speed)


def compare(trajectory, samples, origin):
    errors = []
    for sample in samples:
        forward = origin + trajectory.horizontal_speed * sample.time
        height = trajectory.release_height + trajectory.vertical_speed * sample.time - GRAVITY * sample.time**2 / 2
        errors.append(math.hypot(forward - sample.forward, height - sample.height))
    return math.sqrt(statistics.fmean(error**2 for error in errors)), max(errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shot_csv")
    parser.add_argument("--check", help="Optional independent shot at the same measured RPM and launch setting")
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
        samples = read_samples(args.shot_csv)
        if len(samples) < 6:
            raise ValueError("Provide at least six in-flight frames, including the release frame.")
        if args.check:
            if os.path.samefile(args.shot_csv, args.check):
                raise ValueError("Use a different shot for independent validation.")
            held_out = read_samples(args.check)
            if len(held_out) < 3:
                raise ValueError("Provide at least three frames for the independent shot, including release.")
            trajectory = fit(samples)
            origin = held_out[0].forward
            label = "Independent shot"
        else:
            fit_count = len(samples) - len(samples) // 3
            trajectory = fit(samples[:fit_count])
            held_out = samples[fit_count:]
            origin = trajectory.origin
            label = "Withheld frames"
        rmse, peak = compare(trajectory, held_out, origin)
        if not (math.isfinite(rmse) and math.isfinite(peak)):
            raise ValueError("Validation errors exceed the numeric range.")
        entry = trajectory.entry_time(args.opening_height)
    except (OSError, TypeError, ValueError, OverflowError) as error:
        parser.error(str(error))

    print(f"{label} | {len(held_out)} samples | position RMSE {rmse:.3f} in | peak {peak:.3f} in")
    if rmse > args.max_rmse or peak > args.max_error:
        return 1

    if entry is None:
        print("The fitted shot has no descending crossing of the opening height.")
    else:
        print(f"Descending crossing | {entry:.3f} s | {entry * trajectory.horizontal_speed:.3f} in from release")
        if not held_out[0].time <= entry <= held_out[-1].time:
            print("The predicted crossing lies outside the validation time range.")
    elevation = math.degrees(math.atan2(trajectory.vertical_speed, trajectory.horizontal_speed))
    setting = (trajectory.release_height, elevation, trajectory.horizontal_speed, args.rpm, args.opening_height)
    print("-PsimBallisticShot=" + ",".join(f"{value:.9g}" for value in setting))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
