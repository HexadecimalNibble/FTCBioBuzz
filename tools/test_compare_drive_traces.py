import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


COMPARATOR = Path(__file__).with_name("compare-drive-traces.py")
SAMPLE_COLUMNS = [
    "record_type", "elapsed_seconds", "axis", "phase", "phase_elapsed_seconds",
    "phase_duration_seconds", "command_power", "velocity", "velocity_unit", "battery_voltage"
]


class CompareDriveTracesTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.robot = Path(folder.name) / "robot.csv"
        self.sim = Path(folder.name) / "sim.csv"

    def write_trace(self, path, *, motion="Turn (+yaw)", unit="rad/s", volts=12.3,
                    brake_error=0, complete=True, brake_delay=0, zero_power_phase="braking",
                    loaded=False, feed_error=0, powered_drop=0, brake_volts=None, powered_probe=None):
        with path.open("w", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow(SAMPLE_COLUMNS)
            for index in range(151):
                t = index / 100
                writer.writerow(["sample", t, motion, "powered", t, 1.5, 1, t, unit, volts - powered_drop * t])
            if powered_probe is not None:
                time, voltage = powered_probe
                writer.writerow(["sample", time, motion, "powered", time, 1.5, 1, time, unit, voltage])
            phase_start = 1.5
            if loaded:
                for phase, error in (("feeding", feed_error), ("recovery", 0)):
                    for index in range(101):
                        t = index / 100
                        writer.writerow(["sample", phase_start + t, motion, phase, t,
                                         1, 1, 1.5 + error, unit, volts])
                    phase_start += 1
            for index in range(76 if complete else 35):
                t = index / 100
                writer.writerow(["sample", phase_start + brake_delay + t, motion, zero_power_phase, t,
                                 0.75, 0, 1.5 - t + brake_error, unit, volts if brake_volts is None else brake_volts])

    def compare(self, *options):
        return subprocess.run(
            [sys.executable, str(COMPARATOR), str(self.robot), str(self.sim),
             "--max-rmse", "0.05", "--max-error", "0.10", *options],
            capture_output=True, text=True, check=False,
        )

    def test_reports_both_phases_and_angular_units(self):
        self.write_trace(self.robot)
        self.write_trace(self.sim)
        result = self.compare()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("powered | 151 comparisons", result.stdout)
        self.assertIn("braking | 76 comparisons", result.stdout)
        self.assertIn("RMSE 0.000 rad/s", result.stdout)

    def test_braking_error_fails_when_powered_motion_matches(self):
        self.write_trace(self.robot)
        self.write_trace(self.sim, brake_error=0.15)
        result = self.compare()
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertRegex(result.stdout, r"powered.*RMSE 0\.000")
        self.assertRegex(result.stdout, r"braking.*RMSE 0\.150")

    def test_flywheel_comparison_requires_coast_and_reports_rpm(self):
        self.write_trace(self.robot, motion="Flywheel", unit="rpm", zero_power_phase="coasting")
        self.write_trace(self.sim, motion="Flywheel", unit="rpm")
        self.assertIn("expected complete powered and coasting phases", self.compare().stderr)
        self.write_trace(self.sim, motion="Flywheel", unit="rpm", zero_power_phase="coasting")
        result = self.compare()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertRegex(result.stdout, r"coasting.*RMSE 0\.000 rpm")

    def test_loaded_flywheel_checks_for_feed_error_and_recovery(self):
        options = {"motion": "Flywheel", "unit": "rpm", "zero_power_phase": "coasting", "loaded": True}
        self.write_trace(self.robot, **options)
        self.write_trace(self.sim, feed_error=0.15, **options)
        result = self.compare()
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertRegex(result.stdout, r"feeding.*RMSE 0\.150 rpm")
        self.assertRegex(result.stdout, r"recovery.*RMSE 0\.000 rpm")
        self.assertIn("drop from feed start | robot 0.000 rpm / sim 0.150 rpm", result.stdout)

    def test_loaded_flywheel_must_be_compared_against_a_loaded_trace(self):
        options = {"motion": "Flywheel", "unit": "rpm", "zero_power_phase": "coasting"}
        self.write_trace(self.robot, loaded=True, **options)
        self.write_trace(self.sim, **options)
        result = self.compare()
        self.assertEqual(result.returncode, 2)
        self.assertIn("paired with another loaded trace", result.stderr)

    def test_requires_matched_supply_even_with_identical_motion(self):
        self.write_trace(self.robot, volts=12.0)
        self.write_trace(self.sim, volts=13.0)
        result = self.compare()
        self.assertEqual(result.returncode, 2)
        self.assertIn("voltage mismatch", result.stderr)
        self.assertEqual(self.compare("--max-voltage-delta", "1.01").returncode, 0)

    def test_equal_mean_supply_can_still_fail_the_peak_voltage_check(self):
        self.write_trace(self.robot, volts=13, powered_drop=1)
        self.write_trace(self.sim, volts=12.25, brake_volts=13)
        result = self.compare()
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("peak voltage error 0.750 V", result.stdout)
        result = self.compare("--max-voltage-error", "0.5")
        self.assertEqual(2, result.returncode)
        self.assertIn("powered voltage mismatch", result.stderr)
        self.assertIn("peak voltage error 0.750 V", result.stderr)

    def test_peak_check_finds_a_sag_between_velocity_grid_points(self):
        self.write_trace(self.robot, powered_probe=(0.505, 11))
        self.write_trace(self.sim)
        result = self.compare("--max-voltage-error", "0.1")
        self.assertEqual(2, result.returncode)
        self.assertIn("peak voltage error 1.300 V at 0.505 s", result.stderr)

    def test_conflicting_samples_at_the_same_phase_time_are_rejected(self):
        self.write_trace(self.robot, powered_probe=(0.5, 11))
        self.write_trace(self.sim)
        result = self.compare()
        self.assertEqual(2, result.returncode)
        self.assertIn("conflicting powered samples at 0.500000000 s", result.stderr)

    def test_peak_check_uses_samples_before_the_command_switch(self):
        self.write_trace(self.robot, volts=13, powered_drop=1)
        self.write_trace(self.sim, volts=13, powered_drop=1)
        with self.sim.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        before_switch = next(row for row in rows if row["phase"] == "powered" and row["phase_elapsed_seconds"] == "1.5")
        before_switch["battery_voltage"] = "13"
        with self.sim.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=SAMPLE_COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
        result = self.compare("--max-voltage-error", "0")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("peak voltage error 0.000 V", result.stdout)

    def test_voltage_export_interpolates_sag_and_aligns_the_brake_command(self):
        self.write_trace(self.robot, volts=13, powered_drop=1, brake_volts=12.8, brake_delay=0.03)
        result = subprocess.run(
            [sys.executable, str(COMPARATOR), str(self.robot), "--voltage-replay-out", str(self.sim)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(0, result.returncode, result.stderr)
        with self.sim.open(newline="", encoding="utf-8") as replay:
            points = {float(row["elapsed_seconds"]): float(row["battery_voltage"]) for row in csv.DictReader(replay)}
        self.assertEqual(451, len(points))
        self.assertAlmostEqual(12.995, points[0.005])
        self.assertAlmostEqual(11.505, points[1.495])
        self.assertEqual(12.8, points[1.5])
        self.assertEqual(12.8, points[2.25])

    def test_refuses_truncated_and_late_braking(self):
        self.write_trace(self.robot)
        self.write_trace(self.sim, complete=False)
        self.assertIn("incomplete braking", self.compare().stderr)
        self.write_trace(self.sim, brake_delay=0.2)
        result = self.compare()
        self.assertEqual(result.returncode, 2)
        self.assertIn("braking did not start on time", result.stderr)

    def test_legacy_forward_input_still_compares_with_optional_measured_voltage(self):
        with self.robot.open("w", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow(["record_type", "axis", "elapsed_seconds", "velocity_inches_per_second"])
            for index in range(151):
                t = index / 100
                writer.writerow(["sample", "Forward (+X)", t, t])
        self.write_trace(self.sim, motion="Forward (+X)", unit="in/s")
        result = self.compare()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Legacy inputs cover the powered phase only.", result.stdout)
        self.assertIn("voltage unavailable in legacy data", result.stdout)
        self.assertIn("voltage mismatch", self.compare("--robot-voltage", "11.8").stderr)
        timed_voltage = self.compare("--robot-voltage", "12.3", "--max-voltage-error", "1")
        self.assertEqual(2, timed_voltage.returncode)
        self.assertIn("needs overlapping measured samples", timed_voltage.stderr)
        replay = subprocess.run(
            [sys.executable, str(COMPARATOR), str(self.robot), "--voltage-replay-out", str(self.robot.parent / "voltage.csv")],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(2, replay.returncode)
        self.assertIn("Voltage replay requires the powered and braking or coasting phases", replay.stderr)


if __name__ == "__main__":
    unittest.main()
