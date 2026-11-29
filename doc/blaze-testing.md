# Test BioBuzz with one APK

Use the **bench APK** for Teleop, Auto, and every timing profile. Install it once. The capture script waits for Teleop, counts windows after warm-up, prompts for STOP, and writes the results. The Driver Station still controls all robot motion.

## Quick bench test

1. Put the robot on stable blocks with all four wheels clear. Unload the flywheel and intake, clear the turret's sweep, and connect the Control Hub to the PC over ADB. Have someone at the Driver Station ready to press **STOP**.
2. From the FTCBioBuzz root in PowerShell, install and start the capture with one command. This requests two runs to check restart.

   ```powershell
   rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Apk .\build\pedro-apks\FTCBioBuzz-bench.apk -Runs 2
   ```

3. On the Driver Station, select **Biobuzz Teleop** and press **INIT**. Choose Blue with the driver's **Left Bumper** or Red with **Right Bumper**. Leave the profile on **Fast 2-deep** and press **START**.
4. At the capture prompt, hold **Share** and tap **Triangle** on the shooter controller to set the unloaded flywheel to 2,300 RPM. Briefly check forward, strafe, and turn at low power. For a timing comparison, repeat the same inputs across runs. Keep the flywheel on until the script asks for STOP.
5. When the script says **Samples captured**, press **STOP** and verify the drive and flywheel lose power. The flywheel may coast. Without rebooting, INIT and START again with neutral controls. Verify the flywheel stays off until you enable it again. Repeat the run and STOP when prompted.

The script prints the path to **summary.md** and saves **samples.csv** and **robot.log** next to it under `build/blaze-logs/`. The report checks whether each run produced enough data and logged cleanup. For Fast profiles it also checks fresh native pose, native flywheel replies, and rising timeout or drop counters. Review the reported findings before tuning. A cleanup log cannot verify physical STOP.

For a stationary check with the flywheel off, omit `-Runs 2` and add `-PoseOnly`. Once the APK is installed, omit `-Apk` from later captures. Use `-Serial <adb-serial>` if more than one device is connected.

## Compare profiles only when needed

On the **Biobuzz Teleop INIT** screen, use the driver's **D-pad left/right** to select a profile. The selection is fixed when you press START and resets to the build default on the next INIT. Auto uses its normal configured backend.

| Profile | When to use it |
| --- | --- |
| **Fast 2-deep** | Default first test. Native Pinpoint and flywheel feedback with up to two bulk reads outstanding. |
| **Fast 1-deep** | Try if two outstanding reads add queue delay or timeouts. |
| **Fast 2-deep reply** | Try to see whether refilling after a matched reply improves accepted feedback. |
| **Blaze drive only** | Compare Blaze drive writes with SDK pose and shooter feedback. |
| **SDK baseline** | Compare with SDK drive writes, pose and shooter feedback. |

For example, capture three profiles with one command and select a different profile at each INIT. Keep the battery, wiring, flywheel setpoint and drive pattern comparable.

```powershell
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Runs 3 -Samples 25
```

The report compares median drive, pose, and shooter rates, alongside peak drive period and read queue delay. Each reported sample represents about one second. Pick the fastest profile that keeps pose fresh, avoids timeouts, and responds consistently under mixed load. Expect gamepad arrivals, Pinpoint and bulk feedback to run at different rates. If the flywheel shows **SDK loop** in a Fast profile, check its module connection and motor mode. Native flywheel control requires a directly connected hub and `RUN_WITHOUT_ENCODER`. Check the hub topology before interpreting a fallback as a throughput problem. [Protocol limits and tuning rationale](research/blaze-ftc-performance.md)

Use `-Warmup`, `-Samples`, and `-TimeoutSeconds` to adjust capture duration. To regenerate a report from an existing raw log, run the same script with `-LogPath <robot.log>` and the settings used for that capture.

## Robot checks the script cannot perform

- **Drive and pose:** Confirm all four wheels respond correctly to forward, strafe and turn. With drive neutral, move or turn the robot slightly and verify the pose changes correctly.
- **Feed cancellation:** Tap shooter **Cross**, then **Square** within one second. Intake and transfer should stop and the blocker should engage. Repeat and let the feed finish normally. With auto-align active, **Circle** must leave the flywheel off.
- **Auto and loader:** On the same APK, select **Biobuzz Auto** and confirm **HiveUp** with **Cross**. Press and release **Options**, pick the other alliance and **HiveDown**, and verify the new starting pose. Run **Pedro Park Benchmark** under **Tuning** on a clear field to test the Rust park path. D-pad right selects Rust and up/down selects Blue/Red. Use the displayed starting pose. Watch for completion or the eight-second timeout, then check Auto-to-Teleop restart. A full HiveUp run also checks that intake, transfer, and a timed-out garden drive stop when their respective commands end.

## Rebuild or run desktop checks

Build a fresh bench APK from the project root. You can pass the resulting `TeamCode-debug.apk` directly to the script.

```powershell
rtk proxy .\gradlew.bat :TeamCode:assembleDebug -PpedroBlaze=true -PpedroFastTeleop=true
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Apk .\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
```

For a desktop-only check, run the capture-report fixture, the Pedro tests, and the Blaze transport fixtures. The transport fixtures require the prepared Blaze source from the build.

```powershell
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\test-blaze-bench.ps1
rtk cargo test --manifest-path native/Cargo.toml --locked
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\native\blaze-patches\test-transport.ps1
```
