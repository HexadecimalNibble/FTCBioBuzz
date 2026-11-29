"""Compare a Control Hub acceleration trace with a simulator trace."""

import argparse
import bisect
import csv
import math
import statistics


def read_trace(path):
    axes = set()
    samples = {}
    with open(path, newline="", encoding="utf-8-sig") as source:
        for row in csv.DictReader(source):
            if row["record_type"] != "sample":
                continue
            axes.add(row["axis"])
            timestamp = float(row["elapsed_seconds"])
            velocity = float(row["velocity_inches_per_second"])
            if not math.isfinite(timestamp) or not math.isfinite(velocity) or timestamp < 0:
                raise ValueError(f"{path}: invalid timestamp or velocity")
            samples[timestamp] = velocity
    timestamps = sorted(samples)
    if (len(axes) != 1 or len(timestamps) < 2 or timestamps[0] > 0.05
            or timestamps[-1] < 1.5):
        raise ValueError(f"{path}: expected one complete 1.5-second acceleration run")
    # Reject sparse traces rather than allowing interpolation to hide long missing spans.
    if any(b - a > 0.12 for a, b in zip(timestamps, timestamps[1:])):
        raise ValueError(f"{path}: missing more than 120 ms between samples")
    return axes.pop(), timestamps, [samples[t] for t in timestamps]


def interpolate(trace, time):
    _, timestamps, velocities = trace
    high = bisect.bisect_left(timestamps, time)
    if timestamps[high] == time:
        return velocities[high]
    low = high - 1
    fraction = (time - timestamps[low]) / (timestamps[high] - timestamps[low])
    return velocities[low] + fraction * (velocities[high] - velocities[low])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_csv", help="Control Hub Acceleration Measurement CSV")
    parser.add_argument("sim_csv", help="Simulator CSV for the same axis and voltage")
    parser.add_argument("--max-rmse", required=True, type=float, help="Velocity RMSE limit in in/s")
    parser.add_argument("--max-error", required=True, type=float, help="Peak velocity error limit in in/s")
    args = parser.parse_args()
    for limit in (args.max_rmse, args.max_error):
        if not math.isfinite(limit) or limit < 0:
            parser.error("Error limits must be finite and nonnegative.")
    try:
        real = read_trace(args.robot_csv)
        simulated = read_trace(args.sim_csv)
        if real[0] != simulated[0]:
            raise ValueError("Robot and simulator must use the same drive axis.")
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))

    start = max(real[1][0], simulated[1][0])
    times = [index / 100 for index in range(math.ceil(start * 100), 151)]
    errors = [interpolate(simulated, time) - interpolate(real, time) for time in times]
    rmse = math.sqrt(statistics.fmean(error ** 2 for error in errors))
    peak = max(abs(error) for error in errors)
    print(f"{real[0]} | {len(times)} comparisons | velocity RMSE {rmse:.3f} in/s | peak {peak:.3f} in/s")
    return 0 if rmse <= args.max_rmse and peak <= args.max_error else 1


if __name__ == "__main__":
    raise SystemExit(main())
