"""Compare Control Hub drive or flywheel measurements with the simulator."""

import argparse
import bisect
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import statistics
from typing import Optional

MAX_SAMPLE_GAP = 0.12
VOLTAGE_SAMPLES_PER_SECOND = 200


@dataclass
class Phase:
    duration: float
    power: float
    timestamps: list
    velocities: list
    voltages: Optional[list]
    measured_voltage: bool


def read_trace(path, fallback_voltage=None):
    motions = set()
    phase_settings = {}
    phase_samples = {}
    phase_starts = {}
    with open(path, newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        has_phases = "phase" in (reader.fieldnames or ())
        for row in reader:
            if row["record_type"] != "sample":
                continue
            name = row["phase"] if has_phases else "powered"
            unit = row["velocity_unit"] if has_phases else "in/s"
            motions.add((row["axis"], unit))
            timestamp = float(row["phase_elapsed_seconds"] if has_phases else row["elapsed_seconds"])
            velocity = float(row["velocity"] if has_phases else row["velocity_inches_per_second"])
            settings = (
                (float(row["phase_duration_seconds"]), float(row["command_power"]))
                if has_phases else (1.5, 1.0)
            )
            duration, power = settings
            if (not all(map(math.isfinite, (timestamp, velocity, duration, power))) or timestamp < 0
                    or duration <= 0 or abs(power) > 1):
                raise ValueError(f"{path}: invalid timestamp, motion, or command")
            previous_settings = phase_settings.setdefault(name, settings)
            if previous_settings != settings:
                raise ValueError(f"{path}: {name} command changed during the measurement")
            if has_phases:
                elapsed = float(row["elapsed_seconds"])
                start = elapsed - timestamp
                first_start = phase_starts.setdefault(name, start)
                if not math.isfinite(start) or abs(start - first_start) > 2e-9:
                    raise ValueError(f"{path}: inconsistent {name} phase clock")
            recorded_voltage = row.get("battery_voltage")
            voltage = float(recorded_voltage) if recorded_voltage else fallback_voltage
            if has_phases and not recorded_voltage:
                raise ValueError(f"{path}: missing measured battery voltage")
            if voltage is not None and (not math.isfinite(voltage) or voltage <= 0):
                raise ValueError(f"{path}: invalid battery voltage")
            sample = velocity, voltage, bool(recorded_voltage)
            samples = phase_samples.setdefault(name, {})
            if samples.setdefault(timestamp, sample) != sample:
                raise ValueError(f"{path}: conflicting {name} samples at {timestamp:.9f} s")

    if len(motions) != 1:
        raise ValueError(f"{path}: expected samples for one motion")
    motion = motions.pop()
    if not motion[0] or motion[1] not in {"in/s", "rad/s", "rpm"}:
        raise ValueError(f"{path}: invalid motion axis or velocity unit")
    zero_power_phase = "coasting" if motion[1] == "rpm" else "braking"
    required_phases = ["powered"]
    if has_phases:
        if motion[1] == "rpm" and {"feeding", "recovery"} & phase_samples.keys():
            required_phases.extend(("feeding", "recovery"))
        required_phases.append(zero_power_phase)
    if phase_samples.keys() != set(required_phases):
        raise ValueError(f"{path}: expected complete {' and '.join(required_phases)} phases")
    if has_phases:
        for previous, current in zip(required_phases, required_phases[1:]):
            transition = phase_starts[current] - phase_starts[previous]
            duration = phase_settings[previous][0]
            if transition < duration - 2e-9 or transition > duration + MAX_SAMPLE_GAP:
                raise ValueError(f"{path}: {current} did not start on time")

    phases = {}
    for name in required_phases:
        samples = phase_samples[name]
        duration, power = phase_settings[name]
        timestamps = sorted(samples)
        if len(timestamps) < 2 or timestamps[0] > 0.05 or timestamps[-1] < duration:
            raise ValueError(f"{path}: incomplete {name} phase")
        if any(b - a > MAX_SAMPLE_GAP for a, b in zip(timestamps, timestamps[1:])):
            raise ValueError(f"{path}: missing more than 120 ms between {name} samples")
        velocities, voltages, measured_voltage = zip(*(samples[time] for time in timestamps))
        if name == "powered" and (power == 0 or not any(velocities)):
            raise ValueError(f"{path}: no powered motion recorded")
        if name in {"feeding", "recovery"} and power != phase_settings["powered"][1]:
            raise ValueError(f"{path}: {name} must hold the spin-up command power")
        if name == zero_power_phase and power != 0:
            raise ValueError(f"{path}: {name} phase has nonzero command power")
        phases[name] = Phase(duration, power, timestamps, velocities,
                             None if any(voltage is None for voltage in voltages) else voltages,
                             all(measured_voltage))
    return motion, phases


def interpolate(timestamps, values, time):
    high = bisect.bisect_left(timestamps, time)
    if timestamps[high] == time:
        return values[high]
    low = high - 1
    fraction = (time - timestamps[low]) / (timestamps[high] - timestamps[low])
    return values[low] + fraction * (values[high] - values[low])


def write_voltage_replay(robot_csv, output):
    motion, phases = read_trace(robot_csv)
    if len(phases) < 2:
        raise ValueError("Voltage replay requires the powered and braking or coasting phases.")
    if any(phase.voltages is None for phase in phases.values()):
        raise ValueError("Voltage replay requires measured battery voltage throughout the trace.")
    path = Path(output)
    if path.resolve() == Path(robot_csv).resolve():
        raise ValueError("Save the voltage replay separately from the original robot trace.")

    points = {}
    elapsed = 0.0
    for phase in phases.values():
        for sample in range(math.ceil(phase.duration * VOLTAGE_SAMPLES_PER_SECOND)):
            time = sample / VOLTAGE_SAMPLES_PER_SECOND
            volts = interpolate(phase.timestamps, phase.voltages, max(time, phase.timestamps[0]))
            points[round(elapsed + time, 9)] = volts
        elapsed += phase.duration
        points[round(elapsed, 9)] = interpolate(phase.timestamps, phase.voltages, phase.duration)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("elapsed_seconds", "battery_voltage"))
        writer.writerows(points.items())
    print(f"{motion[0]} | {len(points)} voltage points | {elapsed:.3f} s | {path}")


def peak_measured_voltage_error(real, sim):
    if not (real.measured_voltage and sim.measured_voltage):
        return None

    # Endpoints at the command switch can share a timestamp with the next phase.
    # Interpolate only through each trace's last sample before that switch.
    real_end = bisect.bisect_left(real.timestamps, real.duration)
    sim_end = bisect.bisect_left(sim.timestamps, sim.duration)
    if real_end < 2 or sim_end < 2:
        return None
    start = max(real.timestamps[0], sim.timestamps[0])
    end = min(real.timestamps[real_end - 1], sim.timestamps[sim_end - 1])
    if end <= start:
        return None

    # The difference of two linear interpolants reaches its largest absolute
    # value at a sample time from either trace, even between the velocity grid points.
    times = sorted({time for time in (*real.timestamps, *sim.timestamps) if start <= time <= end})
    differences = (
        (abs(interpolate(real.timestamps, real.voltages, time)
             - interpolate(sim.timestamps, sim.voltages, time)), time)
        for time in times
    )
    return max(differences, key=lambda difference: difference[0])


def compare(name, real, sim, args):
    if real.power != sim.power or real.duration != sim.duration:
        raise ValueError(f"Robot and simulator must use the same {name} power and duration.")
    start = max(real.timestamps[0], sim.timestamps[0])
    times = [index / 100 for index in range(math.ceil(start * 100), math.floor(real.duration * 100) + 1)]
    if len(times) < 2:
        raise ValueError(f"Insufficient overlapping samples in the {name} phase.")

    if real.voltages is None or sim.voltages is None:
        supply = "voltage unavailable in legacy data"
    else:
        robot_voltage = statistics.fmean(interpolate(real.timestamps, real.voltages, time) for time in times)
        sim_voltage = statistics.fmean(interpolate(sim.timestamps, sim.voltages, time) for time in times)
        supply = f"robot {robot_voltage:.3f} V / sim {sim_voltage:.3f} V"
        if abs(robot_voltage - sim_voltage) > args.max_voltage_delta:
            raise ValueError(f"{name} voltage mismatch ({supply}, limit {args.max_voltage_delta:.3f} V).")

    peak_voltage = peak_measured_voltage_error(real, sim)
    if peak_voltage is None:
        if args.max_voltage_error is not None:
            raise ValueError(f"{name} peak voltage check needs overlapping measured samples before the phase ends.")
    else:
        error, peak_time = peak_voltage
        supply += f" | peak voltage error {error:.3f} V at {peak_time:.3f} s"
        if args.max_voltage_error is not None and error > args.max_voltage_error:
            raise ValueError(f"{name} voltage mismatch ({supply}, limit {args.max_voltage_error:.3f} V).")

    errors = [interpolate(sim.timestamps, sim.velocities, time) - interpolate(real.timestamps, real.velocities, time)
              for time in times]
    rmse = math.sqrt(statistics.fmean(error ** 2 for error in errors))
    peak = max(abs(error) for error in errors)
    return len(times), supply, rmse, peak


def flywheel_drop(phases):
    feeding = phases["feeding"]
    recovery = phases["recovery"]
    return feeding.velocities[0] - min(min(feeding.velocities), min(recovery.velocities))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_csv", help="Control Hub Acceleration or Flywheel Measurement CSV")
    parser.add_argument("sim_csv", nargs="?", help="Simulator measurement CSV for the same motion")
    parser.add_argument("--voltage-replay-out", help="Export the robot's measured voltage for simulator replay")
    parser.add_argument("--max-rmse", type=float, help="Per-phase velocity RMSE in in/s, rad/s, or rpm")
    parser.add_argument("--max-error", type=float, help="Per-phase peak velocity error in in/s, rad/s, or rpm")
    parser.add_argument("--max-voltage-delta", default=0.25, type=float,
                        help="Maximum difference in mean voltage per phase (default %(default)s V)")
    parser.add_argument("--max-voltage-error", type=float,
                        help="Maximum instantaneous difference between measured voltage traces in each phase")
    parser.add_argument("--robot-voltage", type=float, help="Measured supply voltage for older robot CSVs")
    args = parser.parse_args()
    if args.voltage_replay_out:
        if args.sim_csv is not None:
            parser.error("Voltage replay export takes only the robot CSV.")
        try:
            write_voltage_replay(args.robot_csv, args.voltage_replay_out)
        except (OSError, KeyError, TypeError, ValueError, OverflowError) as error:
            parser.error(str(error))
        return 0
    if args.sim_csv is None or args.max_rmse is None or args.max_error is None:
        parser.error("Comparison requires sim_csv, --max-rmse, and --max-error.")
    for limit in (args.max_rmse, args.max_error, args.max_voltage_delta, args.max_voltage_error):
        if limit is not None and (not math.isfinite(limit) or limit < 0):
            parser.error("Error limits must be finite and nonnegative.")
    if args.robot_voltage is not None and (not math.isfinite(args.robot_voltage) or args.robot_voltage <= 0):
        parser.error("Robot voltage must be positive and finite.")

    try:
        robot_motion, real = read_trace(args.robot_csv, args.robot_voltage)
        sim_motion, sim = read_trace(args.sim_csv)
        if robot_motion != sim_motion:
            raise ValueError("Robot and simulator must use the same motion and velocity unit.")
        loaded_phases = {"feeding", "recovery"}
        if bool(loaded_phases & real.keys()) != bool(loaded_phases & sim.keys()):
            raise ValueError("Loaded flywheel traces must be paired with another loaded trace.")
        metrics = {name: compare(name, real[name], sim[name], args)
                   for name in real if name in sim}
    except (OSError, KeyError, TypeError, ValueError, OverflowError) as error:
        parser.error(str(error))

    axis, unit = robot_motion
    if len(metrics) == 1:
        print("Legacy inputs cover the powered phase only.")
    passed = True
    for name, (count, supply, rmse, peak) in metrics.items():
        print(f"{axis} | {name} | {count} comparisons | {supply} | velocity RMSE {rmse:.3f} {unit} | peak {peak:.3f} {unit}")
        passed &= rmse <= args.max_rmse and peak <= args.max_error
    if "feeding" in metrics:
        print(f"{axis} | drop from feed start | robot {flywheel_drop(real):.3f} rpm / sim {flywheel_drop(sim):.3f} rpm")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
