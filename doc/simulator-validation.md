# Simulator fidelity and robot validation

## What FRC tooling can verify

- WPILib runs the robot program against simulated device interfaces. Physics
  models consume motor commands and return simulated sensor readings. WPILib
  also documents vendor limits and hardware-in-the-loop options. This provides
  repeatable software coverage while physical hardware coverage depends on the
  devices connected to the test.
  [WPILib simulation](https://docs.wpilib.org/en/latest/docs/software/wpilib-tools/robot-simulation/introduction.html)
  [Device simulation](https://docs.wpilib.org/en/latest/docs/software/wpilib-tools/robot-simulation/device-sim.html)
  [Physics simulation](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/physics-sim.html)
- FRC teams use recorded input and response to fit mechanisms and compare
  simulated and real traces. WPILib reports simulated velocity RMSE and other
  fit metrics because measurement errors and unmodeled forces remain after
  fitting. Those measurements are specific to the robot and mechanism.
  [System identification](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/system-identification/introduction.html)
  [Model diagnostics](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/system-identification/viewing-diagnostics.html)

## Applying this to FTCBioBuzz

Use the competition OpModes, command scheduler and Pinpoint-backed Pedro
follower in desktop tests. Exercise both alliances, Auto to Teleop handoff,
actuator shutdown, autonomous reselection and the moving-shot controller.
The auto tests check the parked position and heading in both the Pinpoint
reading and the chassis state. Resetting odometry leaves the chassis in place.
The ideal Pinpoint model also applies the configured pod directions,
resolution and offsets to simulated pod movement. A configuration error can
therefore move the reported pose away from the simulated physical pose.
The same competition cleanup runs after a normal STOP or an exception. The
desktop tests inject a Pinpoint read failure with actuators already powered
and check the outputs before the simulator resets hardware.

The simulator exercises the SDK backend. Android Blaze transactions, actual
radio input, servo behavior, ball pickup and flywheel load remain physical
validation items. The default desktop run exercises the same Rust projection
code through JNI. Use `-PsimRustProjection=false` for a separate Java-only run.
Android USB, I2C, bulk-read cadence and stale-sample handling require separate
Control Hub tests.

## Compare a measured acceleration run

Run **Acceleration Measurement** on the robot on a clear floor and save the
CSV path displayed on the Driver Station. Record the battery voltage and
repeat for forward and strafe. Pull the CSV files from the shown directory.

From the simulator worktree, set the simulated supply to the recorded voltage
and export using the same power and duration as the Control Hub OpMode.
For example, for a measured 12.3 V run:

```bat
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*SimDriveTraceTest" -PexportSimDriveTrace "-PsimBatteryVoltage=12.3"
```

The files are `TeamCode/build/sim-calibration/forward.csv` and `strafe.csv`.
Compare each with the matching robot file. The tool samples both traces every
10 ms, reports velocity RMSE and peak error, and exits with status 1 when a
specified limit is exceeded. This example uses illustrative limits of 5 and
10 in/s. Choose limits that reflect the robot's field tolerances.

```bat
python tools\compare-drive-traces.py robot-forward.csv TeamCode\build\sim-calibration\forward.csv --max-rmse 5 --max-error 10
```

## Evidence to compare before deploying

Use the same commit, hardware configuration, gains and code profile for paired
runs. Save the simulator RLOG, the Control Hub logs and battery voltage. Keep
the route, starting pose, alliance, gamepad input and payload consistent.

| Scenario | Capture and compare |
| --- | --- |
| Drive forward, strafe and turn | Commanded power, Pinpoint pose and velocity, and independent distance or heading measurements. Verify wheel directions with the robot on blocks. |
| Auto for both alliances | Selected route, completion versus timeout, final distance and heading error and Auto to Teleop handoff. Compare the full trajectory and the parked pose. |
| Flywheel and turret | Encoder and command traces, voltage, spin-up time, steady-state error, wrap behavior and recovery after a ball. |
| Moving shot | Actual range, speed, angular speed, flywheel RPM, ball flight time and hit rate. Fit using measured data and check runs held out of the fit. |
| STOP and recovery | STOP mid-drive and mid-feed, repeat OpMode starts and verify wheels, turret, intake, transfer and flywheel outputs return to zero. |
| Android Blaze profiles | Run the same scenarios on the Control Hub using each deployed I/O profile. Check the reported backend, stale-data response and same-process restart. |

Set acceptance ranges before testing and base them on field tolerances and
repeatability. RLOG shots and hits are planar model results. They are not
physical scoring measurements. Until paired runs exist, the simulator is a
software regression check and its physical parameters remain estimates.
