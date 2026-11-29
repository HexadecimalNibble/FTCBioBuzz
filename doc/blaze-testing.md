# BioBuzz BlazeFTC testing and loop tuning

Use this guide to qualify the **Biobuzz Teleop** fast profile before field use. The same APK contains **Biobuzz Auto** and **Pedro Park Benchmark**. Fast Teleop moves Pinpoint reads and flywheel feedback off the Java OpMode thread. It uses the existing OpMode and driver bindings. The rest of the mechanism and Auto scheduling still runs through the existing Java/Kotlin code.

## 1. Prepare the robot and record its configuration

1. Put the robot on stable blocks with all four wheels clear. Clear the turret's sweep, unload game pieces, and keep hands away from the flywheel and drivetrain. Have someone at the Driver Station who can press **STOP** while observing the robot.
2. Charge the battery and record its voltage at the start of each run. Use the same battery and the same hardware configuration for each software comparison.
3. Record the Control Hub OS and firmware and the Robot Controller and Driver Station app versions. Record any Expansion Hub firmware and whether its data connection is RS485 or USB. Keep a single data connection to the Expansion Hub. Restart the Control Hub after any wiring change and confirm the active hardware configuration.
4. Record the physical hub and port for `ShooterMotor1`, all four drive motors, and the Pinpoint I²C device. Write down the Pinpoint model, device firmware, and I²C bus. Native Pinpoint and flywheel testing requires their devices to be on directly connected hubs, meaning the embedded Control Hub or a supported USB Expansion Hub. The Java fallback is expected for the flywheel on RS485 or in an incompatible motor mode. If preparation succeeds but the native session is unavailable at start, for example because Pinpoint is on RS485, Teleop continues with SDK localization and shooter control and logs the fallback. An invalid hardware configuration or failed JNI setup can still stop the OpMode.
5. Open the FTCBioBuzz worktree in a PowerShell terminal. Before changing apps, record a known-good APK location so you can restore it with `adb install -r` if needed. Run `rtk proxy adb devices -l` and verify that the Control Hub is the only authorized device. Use `adb -s <serial>` for every command if more than one device is attached.

## 2. Build and label the APKs

Skip this section if you already have the five APKs linked with the implementation. All profiles use the same package and replace one another when installed. `-r` keeps app data, including the active hardware configuration. Save each APK because Gradle overwrites `TeamCode-debug.apk` on the next run.

```powershell
$apk = '.\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk'
$out = '.\build\pedro-apks'
New-Item -ItemType Directory -Force $out | Out-Null

function Build-BioBuzzApk($name, $properties) {
    rtk proxy .\gradlew.bat :TeamCode:assembleDebug --console=plain @properties
    if ($LASTEXITCODE -ne 0) { throw "Build failed for $name" }
    Copy-Item -LiteralPath $apk -Destination (Join-Path $out $name) -Force
}

Build-BioBuzzApk 'FTCBioBuzz-sdk.apk' @('-PpedroBlaze=false')
Build-BioBuzzApk 'FTCBioBuzz-blaze-drive.apk' @('-PpedroBlaze=true','-PpedroFastTeleop=false')
Build-BioBuzzApk 'FTCBioBuzz-blaze-fast-d1.apk' @('-PpedroBlaze=true','-PpedroFastTeleop=true','-PpedroBulkDepth=1')
Build-BioBuzzApk 'FTCBioBuzz-blaze-fast-d2.apk' @('-PpedroBlaze=true','-PpedroFastTeleop=true','-PpedroBulkDepth=2')
Build-BioBuzzApk 'FTCBioBuzz-blaze-fast-d2-reply.apk' @('-PpedroBlaze=true','-PpedroFastTeleop=true','-PpedroBulkDepth=2','-PpedroBulkRefill=reply')
```

The fixed scheduler offers a bulk read about every 1 ms when a slot is free. The reply-driven variant also checks for a free slot immediately after a matched reply and enforces at least 1 ms between submitted bulk requests. Both keep the scheduler for timeouts and recovery. Replies fill a control sample only when they match an outstanding request for that hub. Pinpoint limits native polling to a single transaction with up to four status queries and a 24 ms transaction deadline. Only matching, well-formed replies can update feedback. The existing 100 ms freshness and target lease guards still apply.

## 3. Verify function and STOP before timing

1. Install the depth-two fixed-scheduler APK. Confirm the install prints `Success`.

   ```powershell
   rtk proxy adb install -r .\build\pedro-apks\FTCBioBuzz-blaze-fast-d2.apk
   ```

2. On the Driver Station, verify the correct configuration is active. Select **Biobuzz Teleop** and press **INIT**. Use the driver's **Left Bumper** for Blue or **Right Bumper** for Red when prompted. Leave the robot still while Pinpoint initializes and wait for the ready prompt.
3. Press **START** with controls neutral. Expect **Pinpoint status** to go from `waiting/stale` to `fresh`, and **Native Pinpoint samples (Hz)** to become nonzero. Confirm **Shooter PID backend** shows `Native bulk read` when the flywheel is eligible. `SDK loop` identifies a fallback. If native pose telemetry is absent, inspect the log for `Native Teleop unavailable` and verify the Pinpoint hub topology.
4. Move the robot slowly by hand with the drive neutral. Check that Robot X, Robot Y, and Robot Heading change in the expected directions. Give a short forward, strafe, and turn command at low input, one at a time, and confirm the expected wheel directions. Release the controls after each command and check the wheels stop receiving drive.
5. On the shooter controller, hold **Share** and tap **Triangle** to use the existing 2,300 RPM test setpoint with auto alignment disabled. Keep the turret clear. Confirm RPM rises in the expected direction, shooter power behaves as expected, and **Shooter PID rate (Hz)** rises. Press **Circle** to clear the target. Confirm the power display goes to zero and the flywheel spins down. Check the log for timeouts or sustained stale feedback before continuing.
6. Start the flywheel again. Apply a brief low drivetrain command and have the observer press Driver Station **STOP** while both are active. Verify the drivetrain and flywheel lose drive promptly. A spinning flywheel may coast after zero power. Use a recording of Driver Station and physical hardware to distinguish coast from sustained powered motion.
7. Without rebooting, **INIT** and **START** again. Confirm the new session gets fresh Pinpoint samples and the flywheel can reach its target. Confirm neutral starts with zero drive and that there is no saved flywheel target. Repeat STOP and restart at least three times. If a log shows a JNI load/link failure, OpMode exception, repeated transport timeout, or motion continuing after STOP, stop qualification there and keep the log.
8. Repeat the functional check on any APK and hub topology you intend to time. A hardware configuration change requires rerunning this check before comparing results.

### Control regressions from the code audit

Run these checks on the regenerated APKs. Start on blocks with an unloaded intake and flywheel, except for the clear-field autonomous check.

- In Teleop INIT, verify the saved Auto pose is restored. Leave the robot still during INIT, then START and confirm the initial field heading is correct. Move or turn the robot slightly after START and verify the displayed pose tracks it.
- Briefly drive forward, strafe, and turn after START and after an immediate restart. Verify all four wheels respond, including the front-left wheel. Auto intake counting still uses that encoder and no longer registers another motor controller for it.
- In Teleop, on the shooter controller tap **Cross** to start the feed cycle and **Square** before its one-second wait ends. Verify intake and transfer power stop, the blocker engages, and the canceled cycle does not resume. Repeat once and allow it to complete normally.
- Enable auto-align with the shooter controller's **Triangle**. With the turret area clear, press **Circle** and verify the flywheel remains off on subsequent cycles. STOP with turret auto-align and the flywheel active, then immediately start Teleop again with neutral inputs. Confirm neither mechanism resumes without a new command.
- In Auto INIT, choose an alliance and prepare **HiveUp**. Press and release **Options**, select the other alliance and **HiveDown**, then verify the prepared starting pose corresponds to the second selection. For a clear-field run of HiveUp, leave the intake unloaded and observe intake and transfer at the intake timeout as the routine moves into park. Both must stop whether the command finishes by detection or timeout. If the garden drive times out, verify the old path stops driving during the wait before park begins.

## 4. Capture and interpret the counters

Start a separate log per trial or group. Leave the terminal open and press Ctrl+C to end capture. Replace the file name with the build, workload, and run number. `BioBuzzBlazeTiming` provides a host summary about once per second in Fast Teleop. Missing summary lines on the SDK and drive-only profiles are expected. Record their Driver Station rates separately.

```powershell
New-Item -ItemType Directory -Force .\build\blaze-logs | Out-Null
rtk proxy adb logcat -T 1 -v threadtime -s 'BioBuzzBlazeTiming:I' 'PedroParkTiming:I' 'System.out:I' 'AndroidRuntime:E' '*:S' |
    Tee-Object -FilePath .\build\blaze-logs\d2-mixed-1.log
```

| Measurement | Interpretation |
| --- | --- |
| `drive_hz` | Java Teleop drive updates per second. Repeated calls may use the same gamepad or pose snapshot. |
| `gamepad_hz` | Distinct gamepad timestamps observed by Teleop. Stock SDK 12.0 schedules Driver Station sends every 40 ms, and idle data can be suppressed. Measure with controlled stick motion. A low value alone does not diagnose the Wi-Fi or controller. |
| `pinpoint_hz` and `pose_age_us` | Accepted, ready pose replies per second and age of the latest accepted host snapshot at summary time. `-1` means there is no stored valid snapshot. A retained sample can be older than the 100 ms freshness limit. Host reply rate does not identify individual sensor fusion ticks. |
| `shooter_hz` | If `Shooter PID backend` shows `Native bulk read`, this counts matched replies that actually ran the flywheel controller. With the flywheel off, expect zero. If the backend shows `SDK loop`, the rate is the Java shooter update rate. |
| `drive_peak_us` and `submit_peak_us` | Longest Java drive period and longest time from the start of that drive update through submission to the drivetrain. Neither includes time from physical stick movement to the RC. |
| `pin_timeout`, `pin_rejected`, `pin_retry` | Cumulative transaction expirations, matching failed replies or exhausted retries, and status retries. Use differences between the first and last steady-state lines. Leading zeros are normal. |
| `bulk_timeout`, `bulk_ignored` | Cumulative expired requests and replies rejected as unmatched, duplicate, or out of order. An in-flight reply after switching the shooter off can be ignored normally. Compare steady-state windows. |
| `reads_dispatched`, `reads_dropped` | Cumulative tracked read frames admitted by the writer, and queued reads discarded because they expired or were cancelled. A writer admission is a host event. |
| `read_queue_peak_us`, `bulk_reply_peak_us` | Maximum enqueue-to-writer delay and bulk submission-to-host-receive latency in the window. They include different stages. Do not subtract two maxima to estimate an individual round trip. |
| `bulk_control_peak_us` | Longest interval from a validated bulk frame's arrival at the host reader to submission of the resulting flywheel command. It includes host dispatch, lock wait, and controller math. |
| `scheduler_peak_us` | Longest interval between fast scheduled ticks that acquired the session lock in that window. It counts scheduling and contention effects. |

To tabulate the one-second summaries on the PC, run the following after saving a log. Use Excel or your preferred analysis tool on the CSV.

```powershell
$log = '.\build\blaze-logs\d2-mixed-1.log'
$rows = foreach ($line in Get-Content -LiteralPath $log) {
    if ($line -notmatch 'BioBuzzBlazeTiming\s*:\s*depth=') { continue }
    $row = [ordered]@{ log_time = $line.Substring(0, 18).Trim() }
    foreach ($item in [regex]::Matches($line, '(\w+)=([^\s]+)')) {
        $row[$item.Groups[1].Value] = $item.Groups[2].Value
    }
    [pscustomobject]$row
}
$rows | Export-Csv -NoTypeInformation .\build\blaze-logs\d2-mixed-1.csv
```

The CSV contains one-second maxima. A percentile across those rows is a percentile of window maxima. Measuring raw p95 or p99 of individual replies requires a per-sample trace or hardware capture.

## 5. Run a controlled benchmark

Use 5 seconds to settle after changing workload. Then sample 30 seconds and repeat three times. Use the same floor surface or blocks, alliance, setpoint, stick pattern, and telemetry setup. On blocks, hold the same moderate forward input for three seconds, strafe for three seconds, turn for three seconds, then return to neutral for one second. Repeat that cycle for the drive workload. Keep measured workload changes separate from startup, STOP, and restart.

| Workload | What to do | Diagnostic value |
| --- | --- | --- |
| Pinpoint with neutral controls | START and leave the flywheel off. Once telemetry is stable, record the window. Move the robot by hand in a separate check to confirm pose freshness. | Baseline for localization and background traffic. |
| Pinpoint plus flywheel | Leave the drivetrain neutral and enable the 2,300 RPM setpoint. Record after spin-up. | Shows how much the encoder requests and flywheel writes compete with Pinpoint. |
| Drive without flywheel | Run the repeatable stick pattern, with flywheel off. | Measures Java drive cadence and command load before the flywheel is added. |
| Mixed Teleop | Repeat the stick pattern with the flywheel running, then repeat with normal turret and intake activity. | Tests the performance that matters in a match and identifies the load that changes it. |

1. Record depth-two fixed-scheduler results first. Then alternate depth one and depth two under identical workload. Keep `reads_dropped`, `bulk_timeout`, and `pin_timeout` side by side with `shooter_hz`, `read_queue_peak_us`, `drive_peak_us`, and `pose_age_us`.
2. Compare depth-two reply-driven against depth-two scheduler only after both pass the STOP checks. If the reply-driven profile improves accepted samples or tail behavior without increasing failures or hurting drive responsiveness, keep it for the robot's topology. A higher drive tick count with worse queue delay is a regression.
3. Use the SDK and Blaze drive-only APKs only when you need to isolate which stage helped. For example, compare SDK and Blaze drive-only to isolate drivetrain writes, or Blaze drive-only and Fast Teleop to isolate off-thread localization and flywheel control. Keep Rust geometry constant for those comparisons.
4. For a driver-response test, record stick and robot or monitor a reproducible physical trigger using a high-frame-rate camera. Repeat at least 20 transitions and report the distribution from the physical trigger to first motion. The host `submit_peak_us` is useful for narrowing a slowdown and cannot establish physical input-to-motion timing by itself.

## 6. Get the fastest stable loop times

1. **Pick the right bottleneck first.** About 1 kHz is an encoder-reply target for favorable direct links and light competing traffic. Blaze's published test rates for full Pinpoint-dependent work are around 200–250 Hz. FTC SDK input transmission opportunities are about 25 Hz on the default version. A 1 ms scheduler does not create new feedback samples. [Transport measurements and references](research/blaze-ftc-performance.md)
2. **Choose a direct path for the flywheel.** If `Shooter PID backend` is `SDK loop`, verify `ShooterMotor1` hub location and motor mode. A direct Control Hub or supported USB Expansion Hub can use native feedback in `RUN_WITHOUT_ENCODER`. Preserve the existing direction and mode configuration. If the flywheel and Pinpoint contend on the same direct link, compare moving the flywheel to a separately connected hub using the approved robot configuration. Qualify USB separately from RS485 and retest STOP after changing the wiring. Keep the trajectory and gains constant during the transport comparison.
3. **Choose depth by accepted throughput and latency together.** If depth one leaves the link idle while replies are still healthy, depth two can fill those gaps. If depth two increases queue delays, timeouts, or pose age under drive load, choose depth one. Keep the reply-driven variant only if it improves steady-state behavior against the same depth. Avoid increasing the in-flight depth beyond two on the basis of timer Hz.
4. **Remove live SDK work from the critical Java path when it dominates.** If native reply rates are healthy but `drive_hz` stays near 57, use the four workloads to isolate mechanism reads or OpMode work. Measure NextFTC mechanism updates, turret hardware reads, telemetry flush, and drivetrain update as separate stages before moving the slow consumer off-thread. Use one bulk snapshot per hub wherever compatible. Run telemetry at a lower cadence than control. Keep state changes and button bindings on the OpMode thread while time-sensitive feedback uses its latest validated snapshot.
5. **Use shorter Pinpoint payloads only with a matching firmware-aware driver.** If full pose latency dominates, keep the fastest validated profile while confirming device firmware. Firmware 3+ allows a reduced register window with CRC. Benchmark a 29-byte status, pose, and velocity window first so Pedro velocity consumers retain their inputs. The current native decoder expects 40 bytes. Changing only the SDK bulk scope or CRC setting would make the wire layout incompatible. [Pinpoint wire layouts](research/blaze-ftc-performance.md)
6. **Tune the controller after stabilizing the sample stream.** Save the previous gains. Change one gain at a time, use a repeatable setpoint step, and record rise time, overshoot, settling time, and sustained RPM variation. Track timeout and reply jitter during the same run. A faster but more intermittent feedback stream can be harder to tune. Begin with unloaded spin-ups and test game pieces only once the motion and STOP checks pass.
7. **Improve the remaining transport costs from evidence.** If reusing encoder results and hub placement leave a high queue peak, profile writer and SDK traffic first. Read-frame expiry protects fast requests. Ordinary actuator writes still use Blaze's ordered pathway. An actuator coalescing change must preserve neutral and STOP ordering and be validated on hardware. If queue age is low but `scheduler_peak_us` is high, measure contention and CPU scheduling before reducing the timer period.

## 7. Check Auto and the original loader regression

1. On the final APK select **Biobuzz Auto**, choose the alliance, move the selection to **HiveUp** with **D-pad up/down**, and press **Cross**. Verify the app stays up while paths are constructed and logcat contains `Pedro Rust projection enabled` when Rust is selected. For the built-in projection selector when choosing Auto, use **D-pad right** for Rust or **D-pad left** for Java.
2. For an isolated moving test, select **Pedro Park Benchmark** under **Tuning**. During INIT, use **D-pad right** for Rust and **up/down** for Blue/Red. Position the robot at the displayed pose, clear the whole park route, START, and confirm it stops at completion or the eight-second timeout. Logcat summaries are tagged `PedroParkTiming` and identify the chosen projection, I/O backend, and scenario. Record physical endpoint error separately from Pinpoint error.
3. From Auto, press STOP and immediately INIT and START **Biobuzz Teleop** without restarting the app. Repeat the drive and native flywheel checks. Return to Auto and verify the reverse transition too.

## Desktop verification

```powershell
rtk cargo test --manifest-path native/Cargo.toml --locked
rtk cargo clippy --manifest-path native/Cargo.toml --all-targets --locked -- -D warnings
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\reference\jni-smoke.ps1
rtk proxy .\gradlew.bat :TeamCode:preparePedroBlazeSource -PpedroBlaze=true
rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\native\blaze-patches\test-transport.ps1
```

The transport fixtures exercise timing, reference matching, and the exact bytes and checksums of back-to-back Lynx frames without an Android device. With a checkout of the pinned Pedro upstream, run `rtk proxy powershell -NoProfile -ExecutionPolicy Bypass -File .\reference\regenerate.ps1 -PedroRepository C:\path\to\PedroPathing -ProjectionSmoke`. The projection smoke test compares Rust with Pedro 3.0.2, including invalid parameter guesses, Java fallback, and OpMode class-loader reloads. The Android build cross-compiles and links both ARM libraries. On-robot execution, measured throughput, and physical STOP remain the qualification steps in this guide.
