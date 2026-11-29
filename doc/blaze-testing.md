# BioBuzz bench testing

**One APK. One PowerShell command. Two Teleop runs.** The first run checks drive and flywheel behavior. The second checks that Teleop restarts without rebooting. The script collects timing data while you operate the robot.

## 1. Set up

- Put the robot on stable blocks with all four wheels clear. Unload the intake and flywheel, and clear the turret's sweep.
- Connect the Control Hub to your PC over ADB. Keep someone at the Driver Station ready to press **STOP**.

## 2. Start the capture on your PC

Open PowerShell in the FTCBioBuzz folder and run this command. It installs the bench APK and waits for Teleop to start.

~~~powershell
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Apk .\build\pedro-apks\FTCBioBuzz-bench.apk -Runs 2
~~~

## 3. Run Teleop twice

| When | What to do |
| --- | --- |
| The PC says **Capturing** | On the Driver Station, select **Biobuzz Teleop** and press **INIT**. On the driver controller, use **Left Bumper** for Blue or **Right Bumper** for Red. Leave the profile on **Fast 2-deep**, then press **START** with controls neutral. |
| The PC says **started** | On the shooter controller, hold **Share** and tap **Triangle** to set the unloaded flywheel to 2,300 RPM. Briefly try forward, strafe, and turn at low power. Keep the flywheel on while the script collects samples. |
| The PC says **Samples captured** | Press **STOP** and confirm drive and flywheel power cut. The flywheel may coast. |
| After the first STOP | INIT and START again without rebooting. Confirm the robot stays neutral and the flywheel receives no power until commanded. Repeat the same inputs and press **STOP** when prompted. |

## 4. Read the results

The script prints the report path under **build/blaze-logs/**.

- **summary.md** shows the rates and flags stale pose, missing native flywheel feedback, rising timeouts or drops, and missing software cleanup.
- **samples.csv** contains the timing windows used in the report.
- **robot.log** contains the raw log to share if a run fails.

The cleanup marker confirms that the software returned from cleanup. Watch the robot to verify physical STOP. If the first two runs look good, you can stop here.

## Optional tests

<details>
<summary>Compare timing profiles with the same APK</summary>

During **Biobuzz Teleop INIT**, use the driver's **D-pad left/right** to select a profile. Each INIT returns to the build default. The selection applies only to Teleop.

| Profile | Use it to check |
| --- | --- |
| **Fast 2-deep** | The default, with up to two bulk reads outstanding. |
| **Fast 1-deep** | Whether one outstanding read reduces queue delay or timeouts. |
| **Fast 2-deep reply** | Whether refilling on a matched reply increases the accepted feedback rate. |
| **Blaze drive only** | Blaze drive writes with SDK pose and shooter feedback. |
| **SDK baseline** | SDK drive writes, pose, and shooter feedback. |

For three captures, run the command below and choose a different profile on each INIT. Keep the battery, wiring, flywheel setpoint, and stick pattern comparable.

~~~powershell
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Runs 3 -Samples 25
~~~

Choose the fastest profile that keeps pose fresh and queue delay and timeouts low. Gamepad arrivals, Pinpoint, and flywheel feedback have different rates. If a Fast profile shows **SDK loop** for the shooter, check that the motor is on a directly connected hub and uses **RUN_WITHOUT_ENCODER**. [Timing limits and tuning notes](research/blaze-ftc-performance.md)

</details>

<details>
<summary>Check drive, feed controls, or Auto</summary>

- **Drive and pose.** Check that all four wheels respond correctly. With drive neutral, move or turn the robot slightly and verify the displayed pose changes correctly.
- **Feed cancellation.** Tap **Cross**, then **Square** on the shooter controller within one second. Intake and transfer should stop and the blocker should engage. Repeat and let the feed finish normally. With auto-align active, press **Circle** and confirm the flywheel stays off.
- **Auto reselection.** In **Biobuzz Auto**, confirm **HiveUp** with **Cross**. Press and release **Options**, pick the other alliance and **HiveDown**, then verify the new starting pose.
- **Rust park path.** On a clear field, run **Pedro Park Benchmark** under **Tuning**. Use **D-pad right** for Rust and **up/down** for Blue/Red. Start from the displayed pose. Check completion or the eight-second timeout, then switch from Auto to Teleop without rebooting. During a full HiveUp run, also check that intake, transfer, and a timed-out garden drive stop when their commands end.

</details>

<details>
<summary>Capture again, rebuild the APK, or run desktop tests</summary>

| If you want to… | Change the capture command |
| --- | --- |
| Capture again with the installed APK | Omit the **-Apk** option and its path. |
| Test pose only with the flywheel off | Add **-PoseOnly** and omit **-Runs 2** for a single run. |
| Choose a Control Hub when multiple devices are connected | Add **-Serial** followed by its ADB serial. |
| Analyze a saved log | Use **-LogPath** followed by the path to **robot.log**, with the original capture settings. |
| Change capture length | Use **-Warmup**, **-Samples**, or **-TimeoutSeconds**. Samples are logged about once per second. |

To rebuild and capture, run:

~~~powershell
rtk proxy .\gradlew.bat :TeamCode:assembleDebug -PpedroBlaze=true -PpedroFastTeleop=true
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\blaze-bench.ps1 -Apk .\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
~~~

To run desktop checks:

~~~powershell
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\test-blaze-bench.ps1
rtk cargo test --manifest-path native/Cargo.toml --locked
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\native\blaze-patches\test-transport.ps1
~~~

The transport checks use the Blaze source prepared by the Android build.

</details>
