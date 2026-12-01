import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


FITTER = Path(__file__).with_name("fit-ballistic-shot.py")


class FitBallisticShotTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.calibration = Path(directory.name) / "calibration.csv"
        self.validation = Path(directory.name) / "validation.csv"
        self.trace = Path(directory.name) / "MovingShot_test.csv"

    def write_shot(self, path, *, origin=12, late_error=0, first_time=0):
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("time_seconds", "forward_inches", "height_inches"))
            for frame in range(12):
                time = frame * 0.06 + first_time
                height = 20 + 144 * time - (9.80665 / 0.0254) * time**2 / 2
                writer.writerow((time, origin + 80 * time, height + (late_error if frame >= 8 else 0)))

    def run_fitter(self, *options):
        return subprocess.run(
            [sys.executable, str(FITTER), str(self.calibration), "--rpm", "3000",
             "--opening-height", "40", "--max-rmse", "0.5", "--max-error", "0.75", *options],
            text=True, capture_output=True, check=False,
        )

    def write_moving_shot(self, *, lateral_error=0, vx=22, vy=74):
        with self.validation.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("time_seconds", "field_x_inches", "field_y_inches", "height_inches"))
            for frame in range(12):
                time = frame * 0.08
                height = 20 + 180 * time - (9.80665 / 0.0254) * time**2 / 2
                x = 43 + vx * time + (lateral_error if frame >= 8 else 0)
                writer.writerow((time, x, 51 + vy * time, height))

    def write_trace(self, *, last_time=1.03125, last_pose=1, last_rpm=4000, samples=None):
        with self.trace.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("time_seconds", "pose_usable", "field_x_inches", "field_y_inches",
                             "chassis_heading_degrees", "field_vx_inches_per_second",
                             "field_vy_inches_per_second", "chassis_omega_radians_per_second",
                             "turret_bearing_degrees", "flywheel_rpm", "feed_command_active"))
            if samples is None:
                samples = ((1, 1, 28, -18, 1.5, 179, 3500), (last_time, last_pose, 32, -22, 2.5, -179, last_rpm))
            for time, usable, vx, vy, omega, bearing, rpm in samples:
                writer.writerow((time, usable, 43, 51, 0, vx, vy, omega, bearing, rpm, 1))

    def trace_options(self, release="1.015625"):
        return ("--check-moving", str(self.validation), "--moving-trace", str(self.trace),
                "--moving-release-time", release, "--max-trace-gap", "0.04", "--moving-pivot-offset", "-3", "4")

    def moving_options(self):
        return ("--check-moving", str(self.validation), "--moving-rpm", "3750",
                "--moving-bearing", "90", "--moving-chassis-velocity", "30", "-20", "2",
                "--moving-pivot-offset", "-3", "4")

    def test_moving_validation_includes_translation_turn_and_release_rpm(self):
        self.write_shot(self.calibration)
        self.write_moving_shot()
        result = self.run_fitter(*self.moving_options())
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("Independent moving shot | 12 samples | position RMSE 0.000 in", result.stdout)
        self.assertIn("Descending crossing | 0.803 s | field x=60.677 in, y=110.458 in", result.stdout)
        self.assertIn(",80,3000,40", result.stdout)

    def test_moving_validation_reports_a_lateral_miss_at_opening_height(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(lateral_error=3)
        result = self.run_fitter(*self.moving_options())
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("position RMSE 1.732 in | peak 3.000 in", result.stdout)
        self.assertIn("Observed crossing | 0.803 s | field x=63.669 in, y=110.432 in", result.stdout)
        self.assertIn("Crossing error | 2.992 in horizontally | 0.357 ms", result.stdout)
        self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_moving_validation_interpolates_the_teleop_trace_across_bearing_wrap(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-78, vy=-26)
        self.write_trace()
        result = self.run_fitter(*self.trace_options())
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("Teleop feedback | release 1.015625 s | sample gap 31.250 ms", result.stdout)
        self.assertIn("Independent moving shot | 12 samples | position RMSE 0.000 in", result.stdout)

    def test_moving_validation_requires_fit_across_release_time_uncertainty(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-78, vy=-26)
        self.write_trace()
        result = self.run_fitter(*self.trace_options(), "--release-time-uncertainty", "0.015625")
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("Independent moving shot | 12 samples | position RMSE 0.000 in", result.stdout)
        self.assertIn("Release-time uncertainty | 1.000000 to 1.031250 s", result.stdout)
        self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_release_time_uncertainty_accepts_stable_feedback_and_rejects_missing_coverage(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-78, vy=-26)
        self.write_trace(samples=((1, 1, 30, -20, 2, 180, 3750), (1.03125, 1, 30, -20, 2, -180, 3750)))
        result = self.run_fitter(*self.trace_options(), "--release-time-uncertainty", "0.015625")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("RMSE bound 0.000 in | peak bound 0.000 in", result.stdout)
        result = self.run_fitter(*self.trace_options(), "--release-time-uncertainty", "0.02")
        self.assertEqual(2, result.returncode)
        self.assertIn("uncertainty interval must lie inside", result.stderr)
        self.write_trace(samples=((1, 1, 30, -20, 2, 180, 3750),
                                  (1.015625, 1, 30, -20, 2, 180, 3750),
                                  (1.0234375, 1, 30, -20, 2, 180, ""),
                                  (1.03125, 1, 30, -20, 2, 180, 3750)))
        result = self.run_fitter(*self.trace_options(), "--release-time-uncertainty", "0.015625")
        self.assertEqual(2, result.returncode)
        self.assertIn("missing usable flywheel or aiming feedback", result.stderr)

    def test_release_time_uncertainty_covers_the_turn_between_sampled_bearings(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-28, vy=-26)
        self.write_trace(samples=((1, 1, 30, -20, 2, -60, 3750),
                                  (1.015625, 1, 30, -20, 2, -60, 3750),
                                  (1.03125, 1, 30, -20, 2, 60, 3750)))
        limits = ("--max-error", "125", "--max-rmse", "125")
        for release in ("1", "1.015625", "1.03125"):
            with self.subTest(release=release):
                result = self.run_fitter(*self.trace_options(release=release), *limits)
                self.assertEqual(0, result.returncode, result.stderr)
        result = self.run_fitter(*self.trace_options(), *limits, "--release-time-uncertainty", "0.015625")
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_moving_trace_rejects_bad_feedback_near_release(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-78, vy=-26)
        for settings, message in (
            ({"last_pose": 0}, "no usable pose"),
            ({"last_rpm": ""}, "missing usable flywheel or aiming feedback"),
            ({"last_rpm": "NaN"}, "finite feedback and positive RPM"),
            ({"last_time": 1.125}, "exceeds --max-trace-gap"),
            ({"last_time": 1}, "strictly increasing"),
        ):
            with self.subTest(settings=settings):
                self.write_trace(**settings)
                result = self.run_fitter(*self.trace_options())
                self.assertEqual(2, result.returncode)
                self.assertIn(message, result.stderr)
                self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_moving_trace_rejects_extrapolation_and_mixed_feedback_sources(self):
        self.write_shot(self.calibration)
        self.write_moving_shot(vx=-78, vy=-26)
        self.write_trace()
        result = self.run_fitter(*self.trace_options(release="2"))
        self.assertEqual(2, result.returncode)
        self.assertIn("outside the Teleop trace", result.stderr)
        result = self.run_fitter(*self.trace_options(), "--moving-rpm", "3750")
        self.assertEqual(2, result.returncode)
        self.assertIn("either a Teleop trace or manual RPM", result.stderr)

    def test_recovers_known_launch_calibration_using_withheld_frames(self):
        self.write_shot(self.calibration)
        result = self.run_fitter()
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("Withheld frames | 4 samples | position RMSE 0.000 in", result.stdout)
        self.assertIn("Descending crossing", result.stdout)
        setting = next(line for line in result.stdout.splitlines() if line.startswith("-PsimBallisticShot="))
        height, angle, speed, rpm, opening = map(float, setting.split("=")[1].split(","))
        self.assertEqual((20, 80, 3000, 40), (height, speed, rpm, opening))
        self.assertAlmostEqual(math.degrees(math.atan2(144, 80)), angle, 6)

    def test_withheld_frames_can_reject_a_fit_that_matches_early_frames(self):
        self.write_shot(self.calibration, late_error=2)
        result = self.run_fitter()
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("position RMSE 2.000 in | peak 2.000 in", result.stdout)
        self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_independent_trajectory_can_use_a_different_horizontal_origin(self):
        self.write_shot(self.calibration)
        self.write_shot(self.validation, origin=36)
        result = self.run_fitter("--check", str(self.validation))
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("Independent shot | 12 samples | position RMSE 0.000 in", result.stdout)

    def test_different_measured_trajectory_fails_independent_validation(self):
        self.write_shot(self.calibration)
        self.write_shot(self.validation, late_error=3)
        result = self.run_fitter("--check", str(self.validation))
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("peak 3.000 in", result.stdout)
        self.assertNotIn("-PsimBallisticShot=", result.stdout)

    def test_identifies_a_cell_crossing_after_the_measured_frames(self):
        self.write_shot(self.calibration)
        result = self.run_fitter("--opening-height", "30")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("predicted crossing lies outside the validation time range", result.stdout)

    def test_requires_release_time_and_separate_validation_input(self):
        self.write_shot(self.calibration, first_time=0.02)
        result = self.run_fitter()
        self.assertEqual(2, result.returncode)
        self.assertIn("release frame must have time zero", result.stderr)

        self.write_shot(self.calibration)
        result = self.run_fitter("--check", str(self.calibration))
        self.assertEqual(2, result.returncode)
        self.assertIn("Use a different shot for independent validation", result.stderr)


if __name__ == "__main__":
    unittest.main()
