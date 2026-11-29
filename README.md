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
| SDK | No flags | SDK hardware I/O with Rust projection available for HiveUp. |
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
