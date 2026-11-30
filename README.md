# FTCBioBuzz

Robot Controller project for BioBuzz. Team OpModes and robot code are in [TeamCode](TeamCode/src/main/java/org/firstinspires/ftc/teamcode). The project uses FTC SDK 12.0, NextFTC, and Pedro Pathing. All build profiles retain the existing Driver Station OpModes.

## Build and install

Open the repository root in Android Studio. Configure the Android SDK, install NDK `27.3.13750724`, and make `git`, `cargo`, `rustup`, and `adb` available on `PATH`. JDK 21 was used to verify the Gradle build. On Windows, run the commands below in PowerShell from the repository root.

```powershell
rtk proxy rustup target add armv7-linux-androideabi aarch64-linux-android
rtk proxy rustup toolchain install nightly-2026-11-26 --profile minimal
rtk proxy rustup target add --toolchain nightly-2026-11-26 armv7-linux-androideabi aarch64-linux-android
rtk proxy cargo install cargo-ndk --version 4.1.2 --locked
rtk proxy .\gradlew.bat :TeamCode:assembleDebug -PpedroBlaze=true -PpedroFastTeleop=true
rtk proxy adb devices -l
rtk proxy adb install -r .\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
```

| Profile | Gradle flags | Behavior |
| --- | --- | --- |
| SDK | No flags | SDK hardware I/O with Rust projection by default for the HiveUp park curve. |
| Blaze | `-PpedroBlaze=true` | Blaze drivetrain writes for Auto and Teleop, SDK localization and mechanisms. |
| Fast Teleop | `-PpedroBlaze=true -PpedroFastTeleop=true` | Native Pinpoint and flywheel feedback in Biobuzz Teleop. `-PpedroBulkDepth=1` or `2` sets the flywheel read depth. The default is `2`. Use `-PpedroBulkRefill=reply` to benchmark rate-capped replenishment after matched replies. |

Blaze builds fetch the exact revision in [upstream.properties](native/blaze-patches/upstream.properties) and apply [the transport patch](native/blaze-patches/transport.patch) from this repository. Gradle then builds the modified Rust code for both ARM ABIs. The first Blaze build needs access to the upstream source and Rust dependencies. A cached source checkout supports Gradle offline builds.

## Test on the robot

Install one APK and use the [one-command bench capture](doc/blaze-testing.md) to record rates, check software cleanup, and compare optional profiles selected from the Teleop INIT screen. The [performance research](doc/research/blaze-ftc-performance.md) gives the protocol limits and source references.

To run the desktop Pedro suite, use `rtk cargo test --manifest-path native/Cargo.toml --locked`. To run the transport fixtures, first prepare the patched source with `rtk proxy .\gradlew.bat :TeamCode:preparePedroBlazeSource -PpedroBlaze=true`, then run `rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\native\blaze-patches\test-transport.ps1`.

## Project layout

- [TeamCode](TeamCode) contains robot configuration, OpModes, and the Android Gradle build.
- [native/pedro-core](native/pedro-core) contains the Rust curve projection and desktop tests.
- [native/pedro-android](native/pedro-android) provides the Pedro JNI boundary.
- [native/pedro-blaze](native/pedro-blaze) contains the Blaze Android bridge and native Teleop control.
- [native/blaze-patches](native/blaze-patches) contains the pinned Blaze transport changes and their host fixtures.

## Desktop robot simulator

From the repository root, run the following with JDK 21 and the project’s
Android SDK and Rust/NDK build setup. Close the Driver Station window to end
the Gradle run.

```bat
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*Simulate.driverStation" -PinteractiveSim
```

FTCodeSim runs the competition `Auto` and `Teleop` classes with simulated
mecanum drive, Pinpoint, intake, transfer, turret and flywheel. The desktop
run uses SDK motor I/O and builds Rust projection through desktop JNI by
default. Use `-PsimRustProjection=false` to build without desktop JNI. Hub
diagnostics and Android Blaze I/O require robot hardware.

- **Biobuzz Auto**. Click **INIT**, choose Blue with **Q** or Red with **E**,
  select **HiveUp** or **HiveDown** with the arrow keys, and confirm with
  **Semicolon** (Cross/A). Click **START** when ready. STOP and switch to Teleop to
  continue from Pinpoint's live pose.
- **Biobuzz Teleop**. Select an alliance during INIT if you are starting
  without an auto. Drive with **W/A/S/D** and turn with **U/O**. Press **R** to
  enable auto-aim and spin up, then press **F** to shoot while driving. Press
  **Semicolon** to run auto intake, **B** to present a test ball to the intake,
  **T** to switch HIVE, **G** to disable auto-aim,
  and **H** to stop the flywheel. With two controllers, gamepad 1 drives and
  gamepad 2 uses Triangle/Y to aim and Cross/A to shoot.

Switching away from the Driver Station releases any held keyboard controls.
A controller input goes neutral after 150 ms without a fresh frame.

After stopping an auto, click **Open Last Auto** in the Driver Station to
open the latest saved autonomous recording in AdvantageScope. With a standard
Windows installation, the button opens the **Biobuzz Auto Replay** field view
with the robot pose attached. Scrub past INIT, then press **Space** to play.
If Windows cannot open the recording, **Show Log** finds it in File Explorer.

For field visualization, connect AdvantageScope to the simulator’s RLOG
server on `localhost:5800` after INIT. Use `-PsimAutoScope` to let FTCodeSim
configure and open an installed AdvantageScope. RLOG recordings go to
`TeamCode/sim-logs/`. Look under `Biobuzz` for turret angle, flywheel RPM,
shot count, shots while moving, HIVE hits, and projectile poses. The desktop
model estimates ball pickup and horizontal flight. A new Auto starts with
three preloaded balls. The model preserves unspent balls across STOP and
consumes only the test balls you present with **B**. The default launch keeps
the deployed `Shooter` settings. Add `-PsimMovingShot` to try compensation
with an estimated projectile speed, or `-PsimBatteryVoltage=12.3` to exercise
a different supply voltage.

Add `"-PsimFieldBalls=4.5,6.75;137,134.75"` to place test balls at the two
HiveUp garden pickup points. Coordinates use Pedro field inches. A powered
intake collects a field ball when its front opening reaches it. The test
layout resets for a new Auto and carries through to Teleop. AdvantageScope
logs the remaining positions as **Biobuzz/Field balls (FTC meters)**.

Run the automated simulation checks without opening the Driver Station with

```bat
.\gradlew.bat :TeamCode:testDebugUnitTest
```

See [simulator fidelity and robot validation](doc/simulator-validation.md)
for the checks covered by the desktop suite and how to compare a measured
Control Hub acceleration run against the model.
