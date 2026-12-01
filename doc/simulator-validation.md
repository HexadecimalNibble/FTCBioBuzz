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
The auto tests compare Pinpoint and chassis position and heading when the park
command ends. They also verify that the chassis comes to rest within the
parking tolerances after STOP for both routes and alliances. Resetting
odometry leaves the chassis in place.
Teleop takes the live Pinpoint pose across the transition without recalibrating
the IMU. The handoff test moves the chassis between Auto STOP and Teleop INIT,
then checks that Teleop sees that movement.
`Open Last Auto` opens a temporary replay covering START through STOP.
This starts at the selected Auto pose and skips the placement that happens
during INIT. The original recording retains the full setup timeline.
STOP clears the simulated output commands while preserving chassis momentum,
flywheel spin and encoder counts. The simulator advances the disabled
interval before the next INIT reads Pinpoint. It uses the modeled zero-power
behavior and caps catch-up at 30 seconds. Disabled coasting on the hubs still
needs a measured run.
Before the next OpMode callback, including STOP, the desktop plant advances
any elapsed time under the previous commands. It uses steps of at most 5 ms.
For pauses longer than 30 seconds during an OpMode, AdvantageScope reports
the excess as `Biobuzz/Dropped physics time (seconds)`.
STOP also disables PWM on both modeled servo controllers. User OpMode INIT
restores their default PWM ranges and the SDK servo direction and scaling
before user code runs. The modeled mechanism poses persist, and Teleop START
commands the blocker closed. [FTC servo behavior at OpMode STOP](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-using-servos/tech-tip-using-servos.html)
Pinpoint calibrates when powered on, and the manufacturer specifies that the
robot must be stationary during the roughly 250 ms calibration. The desktop
starts with an already powered device. An explicit calibration request
holds the simulated readings for 250 ms. The model does not estimate gyro
bias if the robot moves during calibration.
[goBILDA Pinpoint user guide](https://www.gobilda.com/content/user_manuals/3110-0002-0001%20User%20Guide.pdf)
The ideal Pinpoint model also applies the configured pod directions,
resolution and offsets to simulated pod movement. A configuration error can
therefore move the reported pose away from the simulated physical pose.
The same competition cleanup runs after a normal STOP or an exception. The
desktop tests inject a Pinpoint read failure with actuators already powered
and check the outputs before the simulator resets hardware.
If a stop write fails, shutdown still attempts to stop the other outputs.
Tests reject a wheel write and two mechanism writes and check that the first
error remains visible. The affected actuator's response still depends on
the hub and hardware.
The SDK can report a bad read while returning the previous measurement. The
robot brakes the drivetrain as soon as a sample is rejected and resumes
driving on a fresh sample. If SDK reads remain invalid for 100 ms, the OpMode
stops and shuts down its mechanisms. When Pinpoint reports calibration or
startup, the SDK backend allows up to 500 ms without a trusted sample while
drive and Teleop auto-aim remain paused. Desktop tests cover calibration
recovery and an autonomous shutdown on sustained bad reads.
Teleop pauses auto-aim and closes the feed if Pinpoint rejects a reading
during an auto-aimed shot. After recovery, a new shoot press starts feeding.
Manual shooting remains available during a brief rejected read.
The desktop turret model applies both servo commands and their configured SDK
directions. Its coupling assumes equal effort from the two servos. The FTC
analog input wrapper reports the Control Hub's 3.3 V limit on both encoder
ports. The model rounds each encoder's calibrated signal to millivolts and
wraps it once per revolution. Tests inject non-finite and out-of-range
feedback through the analog input. The robot retains its last good angle,
pauses closed-loop turret positioning and stops a feed using that control.
If manual movement could have gone untracked, automatic aiming waits for
the driver to reset turret zero at a known heading. An interrupted zero
requires three new stable readings with manual turret power released.
Teleop requires a fresh shoot press after recovery. A failed read that
returns an in-range voltage still needs independent detection or hardware
evidence. A ball still in flight when Teleop starts can finish its flight,
and the Teleop hit counter only includes shots launched during Teleop.
The moving-shot tests require a shot launched while moving to reach the
selected cell for each alliance. AdvantageScope reports hits per cell.
Automatic moving-shot feed requires a finite intercept. In RPM-scaled mode,
zero, reversed, or non-finite flywheel speed prevents a shot. After feedback
recovers, the driver needs to press shoot again. A zero reference RPM
selects fixed-speed compensation, which still requires a reachable
intercept. The desktop tests inject lost velocity through the FTC motor
encoder interface. A non-finite SDK reading also stops closed-loop flywheel
power until a finite reading returns.
The simulator's planar cell centers are fixed independently of the robot's
aim coordinates. The default planar model checks the flight path between
physics samples for the first cell it crosses.
[FIRST BIOBUZZ arena manual](https://ftc-resources.firstinspires.org/ftc/game/manual-09)
Simulated ball transport uses the actual shaft turns in each physics step,
limited by the roller that traveled less relative to its nominal speed.
The rollers must travel in the same direction for the ball to move. This
makes spin-up, reversal, and reduced power affect collection and feed timing.
A paused path retains its partial travel, including across STOP and Teleop
INIT. An actual change of transport path starts a new transit.
The model freezes ball travel while either roller is disabled or its command
is off, while the shafts can coast. Disabled wheels also coast. The adapter
keeps the configured command and applies it when the channel is enabled.
A fresh power update also enables the channel, matching the FTC SDK's
Lynx power-command path. [FTC SDK 12.0.0 hardware sources](https://repo.maven.apache.org/maven2/org/firstinspires/ftc/Hardware/12.0.0/Hardware-12.0.0-sources.jar)
The flywheel, intake, and transfer use the FTC `DcMotorImplEx` wrapper in
simulation. Direction changes update encoder readings immediately. The
controller keeps its current shaft command and position target until the
OpMode writes a new command. [FTC SDK 12.0.0 RobotCore sources](https://repo.maven.apache.org/maven2/org/firstinspires/ftc/RobotCore/12.0.0/RobotCore-12.0.0-sources.jar)
The full-speed transit times and disabled ball behavior still need robot data.
The blocker takes time to travel between its commanded positions. Feed
checks use the simulated gate position, and AdvantageScope logs that
position alongside the command and PWM state. The FTC wrappers apply
servo direction and range scaling before commands reach the PWM model.
Disabling PWM pauses the modeled blocker and removes turret effort.
The disabled blocker is assumed to stay where it stopped. Actual
movement without PWM depends on the servo and load.
[REV Servo Hub channel power](https://docs.revrobotics.com/rev-crossover-products/servo/servo-hub/channel-power)
The default travel time is an estimated
80 ms from engaged to retracted. Set `-PsimBlockerTravelSeconds` to a
measured travel time for the interactive or calibration runs. The model
uses the same speed in both directions.
When a physics step crosses the gate clearance point, the simulator
advances the blocked and clear portions separately.
The simulator also estimates each release within a step from the average
roller travel rate and splits the step at that moment.
The projectile inherits the chassis motion and turret angle at release.
Any configured flywheel loss starts at release, and the motor and ball
advance for the rest of that step.
In AdvantageScope, expand `Biobuzz/Shot releases` for the numbered release
records. Each shows the release pose, bearing, pre-load RPM, chassis
velocity, turn rate, field-frame pivot offset, and ball launch velocity.
Ballistic shots also show release height. These values come from the
release within the physics step, so multiple releases can appear in one
RLOG frame with distinct plant times. Plant time starts at INIT and
excludes dropped physics time. An Auto replay that starts at START keeps
these original plant times in the release records.
The drive motors use the FTC SDK wrapper for direction and open-loop
commands. The left-front port reads the transfer counter independently of
wheel motion. It reports discrete passages with 8192 ticks per three
passages. `STOP_AND_RESET_ENCODER` zeros the reading and removes drive
effort while subsequent passages continue to count. The drivetrain
controller model covers open-loop drive and encoder reset. The transfer
counter model provides position, and chassis feedback comes from Pinpoint.
Use `-PsimDisconnectedDriveMotors=LFMotor` in an interactive run to
simulate disconnected motor leads. The hub still accepts power and enable
commands, while that wheel contributes no motor effort. The left-front
port's separate transfer encoder continues to report ball passages.
Pinpoint reports the resulting chassis motion. The fault persists when
switching OpModes and appears under `Biobuzz/Disconnected drive motors`
in AdvantageScope. Use comma-separated hardware configuration names for
multiple motors.

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*Simulate.driverStation" -PinteractiveSim -PsimDisconnectedDriveMotors=LFMotor
```

The intake sensor uses the FTC digital-channel wrapper. In INPUT mode it
reads the simulated full-magazine signal. OUTPUT mode starts low and returns
the output bit, and user OpMode INIT restores INPUT mode.
[FTC SDK 12.0.0 hardware sources](https://repo.maven.apache.org/maven2/org/firstinspires/ftc/Hardware/12.0.0/Hardware-12.0.0-sources.jar)
Automatic collection and shooting stop both rollers and close the blocker
when the intake or transfer reports overcurrent after the 250 ms startup
grace period. The simulator tests a stalled transfer through the configured
motor current alert and verifies that a new collection request works after
the load is cleared.
The HiveUp tests place a ball at each alliance's garden and require it to be
in the robot after the autonomous finishes. The intake checks for a ball
along the motion between successive chassis poses. Only roller travel
after the estimated first contact counts toward loading. The front pickup
window is an estimate. For an interactive run, `-PsimFieldBalls` accepts a semicolon-
separated list of `x,y` points in Pedro field inches.
Reverse transfer returns ejected balls to the field, where the intake can
collect them again across OpModes in the same run. The model places each
ball at an estimated resting point six inches beyond the intake, clamped
to the field edges. Rollout distance and wall rebounds need measured data.

The simulator exercises the SDK backend. Android Blaze transactions, actual
radio input, servo behavior, ball pickup and flywheel load remain physical
validation items. The default desktop run exercises the same Rust projection
code through JNI. Use `-PsimRustProjection=false` for a separate Java-only run.
The desktop feeds snapshots to the Java side of Fast Teleop and checks the
SDK-to-native transition, heading reset, and handling of stale velocity.
USB, I2C, and bulk-read timing still require a Control Hub run.

## Compare measured acceleration and braking

Run **Acceleration Measurement** on the robot on a clear floor. During INIT,
use D-pad right for forward, left for strafe, or up for turn. Each run applies
full power for 1.5 seconds, then sets zero power with braking for 0.75 seconds.
Allow room for the complete maneuver and save the CSV displayed on the Driver
Station. The CSV records time, command, velocity, and the Control Hub's
battery voltage. Repeat the three motions on the same surface.

From the simulator worktree, set the simulated supply close to the measured
voltage and run the same measurement routine. For example, for a 12.3 V run:

```bat
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*SimDriveTraceTest" -PexportSimDriveTrace "-PsimBatteryVoltage=12.3"
```

The output directory `TeamCode/build/sim-calibration/` contains `forward.csv`,
`strafe.csv`, and `turn.csv`. Compare each with the matching robot file. The
comparison tool samples both traces every 10 ms and reports velocity RMSE and
peak error for each phase. Translation uses in/s, and turns use rad/s. Set
the limits for the robot's field tolerances. This forward example uses
illustrative limits of 5 and 10 in/s.

```bat
python tools\compare-drive-traces.py robot-forward.csv TeamCode\build\sim-calibration\forward.csv --max-rmse 5 --max-error 10
```

Exit status 1 means a phase exceeded either velocity limit. Exit status 2
identifies incomplete phases, incompatible commands, or a difference in mean
battery voltage above `--max-voltage-delta` (0.25 V by default). Older
acceleration CSVs still compare their powered phase. Supply
`--robot-voltage 12.3` for an older robot trace when its voltage was
recorded separately.

The report includes the largest instantaneous voltage error and when it
occurred. With `--max-voltage-error`, exceeding that limit makes the
traces incompatible. The check uses sample times from both measurements
within their shared pre-switch interval, including points between the
10 ms velocity comparisons. The end-of-phase sample is excluded from the
peak check because the replay can switch supply at that same timestamp.
Both inputs need timed voltage readings to use this limit.

### Replay the measured battery supply

Export a voltage profile from a complete Control Hub trace with per-sample voltage.
The exporter aligns each phase to the matching simulator command and
interpolates the measured voltage onto the 5 ms physics clock.

```powershell
python tools\compare-drive-traces.py robot-forward.csv --voltage-replay-out TeamCode\build\voltage-replay\forward.csv
$voltageReplayDirectory = (Resolve-Path TeamCode\build\voltage-replay).Path
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*SimDriveTraceTest" -PexportSimDriveTrace "-PsimVoltageTraceDir=$voltageReplayDirectory"
```

Name the profiles `forward.csv`, `strafe.csv`, `turn.csv`, `flywheel.csv`
or `flywheel-loaded.csv` to match the exported measurement. For flywheel
replay, run `*SimFlywheelTraceTest` with `-PexportSimFlywheelTrace`.
A measurement without a matching profile uses the configured constant
voltage. The replay supplies voltage to the physics model and the CSV
recorder. It does not estimate how the battery would respond to a
different set of motor commands.

## Compare flywheel spin-up and coast-down

Run **Flywheel Measurement** on the Control Hub with the mechanism unloaded
and stationary.
It uses the competition encoder scale, commands half power for 1.5 seconds,
then selects zero output in FLOAT mode for 2 seconds of coast. It restores
the prior run mode and zero-power behavior afterward. The Driver Station
shows the path to the CSV. Export the simulator sweep at the measured supply
voltage. This example uses 12.3 V.

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*SimFlywheelTraceTest" -PexportSimFlywheelTrace "-PsimBatteryVoltage=12.3"
python tools\compare-drive-traces.py robot-flywheel.csv TeamCode\build\sim-calibration\flywheel.csv --max-rmse 150 --max-error 300
```

The limits are illustrative RPM errors. The comparison reports spin-up and
coast errors separately.

For a loaded pairing, select **Loaded** with D-pad right during INIT. Aim
the stationary robot into a catcher, stage one ball, and hold gamepad 1's
right bumper from START through the end of the test. The same half-power
spin-up is followed by one second of feed and one second of powered
recovery before coast. Releasing the bumper or a transfer jam ends the
test. Verify that one ball actually exits and use the resulting
`FlywheelLoaded_*.csv`. The export above also produces `flywheel-loaded.csv`.

```powershell
python tools\compare-drive-traces.py robot-flywheel-loaded.csv TeamCode\build\sim-calibration\flywheel-loaded.csv --max-rmse 150 --max-error 300
```

The loaded comparison reports feed, recovery and peak RPM drop from the
start of feed. Use the measured drop as a starting point for a new desktop
export with `-PsimFlywheelShotDropRpm`. For example, to try a 300 RPM loss
at 12.3 V:

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*SimFlywheelTraceTest" -PexportSimFlywheelTrace "-PsimBatteryVoltage=12.3" "-PsimFlywheelShotDropRpm=300"
```

The selected value is a fixed RPM drop at ball release, with recovery from
the existing motor model and encoder feedback. The reported drop can be
smaller because the trace samples every 10 ms. The setting also applies to
interactive Driver Station runs and defaults to zero pending measured calibration.
Repeat loaded runs at competition RPM and voltage before using a measured
value across a wider operating range.

For moving-shot tuning, enter the measured horizontal projectile speed
and the RPM of that same shot in `projectileHorizontalSpeedInPerSec` and
`projectileReferenceFlywheelRpm`. The controller scales speed using the
current encoder feedback. A zero reference RPM selects fixed-speed lead.
RPM-scaled compensation pauses automatic feed if the native profile has
stale RPM feedback. The desktop moving-shot example uses the model's
estimated calibration.

### Test a measured shot trajectory

Film a stationary shot from the side with a length reference in the plane
of flight. Record the ball center in inches forward and above the field.
Use elapsed time from release, and keep only unobstructed frames before
impact. Save at least six samples under these CSV columns:

```csv
time_seconds,forward_inches,height_inches
```

The fitter estimates release height, speed, and angle using the simulator's
gravity model. With `--check`, it compares those estimates against a
different filmed shot at the same measured RPM and launcher setting. The
second video can use a different horizontal origin. Without `--check`, the
last third of the frames are withheld for validation. Use position error
limits that reflect the video measurement and the clearance at the cell.

```powershell
python tools\fit-ballistic-shot.py shot.csv --check repeat.csv --rpm 3000 --opening-height 40 --max-rmse 1 --max-error 2
```

The values above are examples. If the fit passes both error limits, the
tool prints the simulator setting and the predicted descending crossing,
if the ball reaches the opening height. The report identifies crossings
outside the validation time range. Check the fit on separate shots
before applying it to driving or a wider range of flywheel speeds.

For the interactive simulator, set `-PsimBallisticShot` to five values from
the same setup. Use release height in inches, launch elevation in degrees
above horizontal, horizontal launch speed in inches per second, flywheel RPM
for that speed, and opening height above the field in inches. This example
uses synthetic calibration values.

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*Simulate.driverStation" -PinteractiveSim -PsimMovingShot "-PsimBallisticShot=20,61,80,3000,40"
```

The simulator counts an entry only if the ball crosses downward through
the opening height inside the cell's horizontal target. It displays flight
height in AdvantageScope under `Biobuzz/Projectile arcs (FTC meters)`.
Missed shots that land in bounds can be collected again. The model uses
gravity and a fixed launch angle, with a horizontal opening at the
configured height. Drag, spin, wall rebounds, and HIVE tipping remain
unmodeled. The recorded entries are geometric checks.

### Check a separate moving shot

To capture feedback during a paired run, press gamepad 2 **Triangle/Y**
during **Biobuzz Teleop** INIT to turn on **Moving-shot capture**. Release
the button before START and drive and shoot with the normal controls.
On STOP, the Control Hub saves `MovingShot_*.csv` in the SDK robot data
directory. The `BioBuzzMovingShot` Robot Controller log entry gives the
full path. On desktop the file goes to `TeamCode/build/sim-calibration`.

Each row has elapsed time from Teleop control startup, field pose and velocity, the
controller's estimate of turret bearing, sampled flywheel RPM, and the
feed command state. The buffer records at most 100 samples per second for
the first 150 seconds and writes the file after sending the shutdown commands.
Unavailable feedback appears as a blank. Use the feed command to locate
the shot window. To select the release sample, identify when the ball
leaves the launcher in footage synchronized to the capture timebase.
Keep the synchronization uncertainty with the measured values.

Fit the launcher from stationary footage, then record a separate moving
shot with the same launcher geometry. Track the ball center in a
calibrated field frame with two synchronized camera views or another 3D
measurement system. Use these columns with release at time zero. Keep
frames on both sides of the downward crossing if visible.

```csv
time_seconds,field_x_inches,field_y_inches,height_inches
```

Use the actual flywheel RPM and the turret's field bearing at release.
Measure the bearing from the launcher, so the ball's tracked trajectory
remains independent. Use counterclockwise degrees from field +X for the
bearing, field inches per second for chassis-center velocity, and
counterclockwise radians per second for chassis turn rate. The pivot
offset is the measured vector from the chassis center to the turret pivot,
resolved in field X and Y at release.
The simulator's numbered release records carry the corresponding model
values. The real run needs independent release measurements.

Use the Teleop trace to supply RPM, bearing, and chassis velocity at the
filmed release. Enter the elapsed Teleop time that corresponds to frame
zero in the ball trajectory CSV. The tool interpolates
between the adjacent valid samples, including across a heading wrap.
It rejects missing feedback, unusable pose, and intervals larger than
`--max-trace-gap`. Choose that limit in seconds based on the capture
rate and how much the robot's motion changes near release.

```powershell
python tools\fit-ballistic-shot.py stationary.csv --check-moving moving.csv --rpm 3000 --opening-height 40 --max-rmse 1 --max-error 2 --moving-trace MovingShot_example.csv --moving-release-time 1.015625 --max-trace-gap 0.04 --moving-pivot-offset -3 4
```

Add `--release-time-uncertainty 0.005` if the clock alignment is uncertain
by up to 5 ms on either side of the selected release time. The tool
requires usable trace coverage across the whole interval and checks
conservative trajectory error bounds, including bearing changes between
samples. The filmed release point and measured field-frame pivot offset
stay fixed while the trace inputs vary. The crossing report uses the
selected release time. A calibration is emitted only when the position
error limits hold across the interval.

The trace uses the controller's estimate of bearing and motion. Check
those against independent measurements when testing sensor accuracy.
With independently measured release inputs, pass them directly.

```powershell
python tools\fit-ballistic-shot.py stationary.csv --check-moving moving.csv --rpm 3000 --moving-rpm 3750 --opening-height 40 --max-rmse 1 --max-error 2 --moving-bearing 90 --moving-chassis-velocity 30 -20 2 --moving-pivot-offset -3 4
```

The examples use synthetic inputs. The stationary fit predicts the moving
shot without fitting any of its frames. It starts at the measured
horizontal release point, scales horizontal and vertical launch speed by
the RPM ratio, and adds chassis translation and the turret pivot's
velocity from the turn. The report gives 3D position error and compares
the predicted opening-height crossing with the crossing interpolated
between filmed frames. The position limits govern whether the tool emits
a calibration. Compare crossing error against the available cell
clearance and account for the video frame interval. Repeat with different
headings, translation directions, turn rates, and RPMs to test the range
of conditions used on the field.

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
repeatability. RLOG shots and hits describe the active simulator model.
Physical scoring needs paired runs on the field. Until paired runs exist,
the simulator provides software regression coverage and its physical
parameters remain estimates.
