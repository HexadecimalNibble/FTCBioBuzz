package org.firstinspires.ftc.teamcode.opmodes

import NewCommandGamepad
import com.pedropathing.follower.ManualDrive
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.math.Pose
import dev.nextftc.robot.opmode.BulkReadHook
import dev.nextftc.robot.opmode.NextOpMode
import dev.nextftc.robot.opmode.NextTeleop
import dev.nextftc.units.RotationsPerMinute
import dev.nextftc.units.degrees
import dev.nextftc.units.rpm
import com.qualcomm.robotcore.util.RobotLog
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.AllianceColor
import org.firstinspires.ftc.teamcode.BioBuzzConstants
import org.firstinspires.ftc.teamcode.RobotData
import org.firstinspires.ftc.teamcode.StopActions
import org.firstinspires.ftc.teamcode.BuildConfig
import org.firstinspires.ftc.teamcode.pedro.FastTeleop
import org.firstinspires.ftc.teamcode.pedro.PedroConstants
import org.firstinspires.ftc.teamcode.robot.BiobuzzRobot
import org.firstinspires.ftc.teamcode.robot.HivePosition
import java.io.File
import java.io.IOException
import java.util.Locale

@NextTeleop(name = "Biobuzz Teleop")
class Teleop private constructor(val robot: BiobuzzRobot, private val stopHook: CompetitionStopHook) :
  NextOpMode(robot, BulkReadHook, stopHook), HexOpMode {
  constructor(robot: BiobuzzRobot) : this(robot, CompetitionStopHook())

  private enum class Profile(val label: String, val depth: Int = 0, val refill: Boolean = false) {
    FAST_D2("Fast 2-deep", 2),
    FAST_D1("Fast 1-deep", 1),
    FAST_REPLY("Fast 2-deep reply", 2, true),
    BLAZE_DRIVE("Blaze drive only"),
    SDK("SDK baseline")
  }

  private var profile = when {
    hardwareMap.appContext == null || !BuildConfig.PEDRO_BLAZE -> Profile.SDK
    !BuildConfig.PEDRO_FAST_TELEOP -> Profile.BLAZE_DRIVE
    BuildConfig.PEDRO_BULK_REFILL_ON_REPLY -> Profile.FAST_REPLY
    BuildConfig.PEDRO_BULK_DEPTH == 1 -> Profile.FAST_D1
    else -> Profile.FAST_D2
  }
  private var timingRunId = 0L
  private var shotTraceEnabled = false
  private var traceToggleHeld = false
  private var shotTrace: MovingShotTrace? = null

  lateinit var driverController: NewCommandGamepad
  lateinit var shooterController: NewCommandGamepad
  private val useFastTeleop = BuildConfig.PEDRO_FAST_TELEOP && hardwareMap.appContext != null
  val follower = PedroConstants.createForTeleop(hardwareMap, useFastTeleop)
  private var fastTeleop: FastTeleop? = null
  private var started = false
  private var lastPoseSamples = 0L
  private var poseRate = 0.0
  private var lastGamepadTimestamp = 0L
  private var gamepadUpdates = 0
  private var gamepadRate = 0.0

  private var manualTurretWasActive = false
  private var timingWindow = 0L
  private var previousDrive = 0L
  private var driveUpdates = 0
  private var longestPeriod = 0L
  private var longestSubmission = 0L
  private var nextTelemetry = 0L
  private var lastShooterUpdates = 0L
  private var driveRate = 0.0
  private var shooterRate = 0.0
  private var lastLongestPeriod = 0L
  private var lastLongestSubmission = 0L

  init {
    // Set telemetry display format to HTML for cooler setup menu
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML)
  }

  fun checkAndSetAllianceColor() {
    // If options pressed at any time, reset alliance info
    if (gamepad1.options) {
      RobotData.allianceColor = null
    }

    // Set alliance color if not previously set
    if (RobotData.allianceColor == null) {
      setAllianceColor(gamepad1, telemetry)
    } else {
      telemetry.addLine("<big><b>Ready to start</b></big>")
    }
  }

  override fun disabledPeriodic() {
    checkAndSetAllianceColor()
    if (gamepad2.triangle && !traceToggleHeld) shotTraceEnabled = !shotTraceEnabled
    traceToggleHeld = gamepad2.triangle
    telemetry.addData("Moving-shot capture (gamepad 2 Triangle/Y)", if (shotTraceEnabled) "On" else "Off")
    if (useFastTeleop) {
      val change = when {
        gamepad1.dpadLeftWasPressed() -> -1
        gamepad1.dpadRightWasPressed() -> 1
        else -> 0
      }
      profile = Profile.entries[(profile.ordinal + change + Profile.entries.size) % Profile.entries.size]
      telemetry.addData("Test profile (D-pad left/right)", profile.label)
    }
  }

  override fun end() = stopHook.stopOnce {
    StopActions.runAll(
      { fastTeleop?.close() },
      { if (started) follower.stop() },
      { if (started) follower.drivetrain.stop() },
      { if (started) robot.finishOpMode() },
      { PedroConstants.endBlaze(follower) },
      ::saveShotTrace,
    )
    if (timingRunId != 0L) RobotLog.ii("BioBuzzBlazeTiming", "event=end run=$timingRunId")
  }

  override fun start() {
    if (Thread.currentThread().isInterrupted) return
    started = true
    robot.shooter.initSystem()
    robot.shooter.engageBlocker()
    if (profile.depth > 0) {
      fastTeleop = FastTeleop.prepare(hardwareMap, follower, profile.depth, profile.refill)
    }
    try {
      if (profile != Profile.SDK) PedroConstants.startBlaze(follower)
      fastTeleop?.let { session ->
        if (!session.activate()) {
          session.close()
          fastTeleop = null
          RobotLog.ww("BioBuzzBlazeTiming", "Native Teleop unavailable. Using SDK localization and shooter.")
        }
      }
      robot.shooter.nativeTeleop = fastTeleop?.takeIf { it.hasNativeShooter() }
    } catch (failure: Throwable) {
      try {
        fastTeleop?.close()
      } finally {
        PedroConstants.endBlaze(follower)
      }
      throw failure
    }
    robot.intake.retractFlowerIntake()

    // Reset telemetry display format
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC)

    // Create teleop controller
    driverController = NewCommandGamepad(gamepad1)
    shooterController = NewCommandGamepad(gamepad2)

    // Bind teleop controls
    // region * Driver *
    driverController.cross.and(driverController.share.negate().and(driverController.options.negate())).onTrue(robot.autoIntake())
    driverController.cross.and(driverController.share).onTrue(instant {
      robot.intake.reverseIntake()
      robot.transfer.reverseTransfer()
    })

    driverController.square.and(driverController.options.negate()).onTrue(instant {
      robot.intake.stopIntake()
      robot.transfer.stopTransfer()
    }.requiring(robot.intake, robot.transfer).setPriority(999))

    // reset imu
    driverController.square.and(driverController.options).onTrue(
      instant {
        if (RobotData.allianceColor == AllianceColor.Red) {
          follower.setHeading(0.0)
        } else {
          follower.setHeading(Math.PI)
        }
      }
    )


    driverController.dpadUp.and(driverController.ps).onTrue(instant {
      // TODO
    })

    // Reset in bottom-left corner w/ robot facing away
    driverController.dpadDown.and(driverController.ps).onTrue(instant {
      if (RobotData.allianceColor == AllianceColor.Red) {
        follower.setPose(Pose(BioBuzzConstants.robotLength / 2, 140.0 - BioBuzzConstants.robotWidth / 2, 0.0))
      } else {
        follower.setPose(Pose(140.0 - BioBuzzConstants.robotLength / 2, BioBuzzConstants.robotWidth / 2, Math.PI))
      }
    })

    driverController.dpadUp.and(driverController.ps.negate()).onTrue(instant { robot.intake.retractFlowerIntake() })

    driverController.dpadDown.and(driverController.ps.negate()).onTrue(instant {
      robot.intake.extendFlowerIntake()
      robot.intake.startIntake()
    })

    // endregion * Driver *
    // region * Shooter *
    val shootCommand = robot.autoShoot(::canFeedShot)

    // region Turret
    shooterController.options.and(shooterController.leftTrigger.isOver(0.2)).onTrue(instant {
      robot.shooter.resetTurretAngle()
    })

    shooterController.share.and(shooterController.rightTrigger.isOver(0.2)).onTrue(instant {
      robot.shooter.resetTurretAngle()
    })

    shooterController.ps.and(shooterController.leftTrigger.isOver(0.2)).and(shooterController.options.negate()).onTrue(instant {
      robot.shooter.setTurretAngle((-90.0).degrees)
    })

    shooterController.ps.and(shooterController.rightTrigger.isOver(0.2)).and(shooterController.options.negate()).onTrue(instant {
      robot.shooter.setTurretAngle(90.0.degrees)
    })
    // endregion

    shooterController.touchpad.onTrue(instant {
      robot.shooter.toggleHivePosition()
    })

    shooterController.triangle.and(shooterController.share.negate()).onTrue(instant {
      robot.shooter.autoAlign = true
    })

    shooterController.cross.and(driverController.share.negate().and(driverController.options.negate())).onTrue(instant {
      if (canFeedShot()) Scheduler.schedule(shootCommand)
    })

    shooterController.square.onTrue(instant {
      robot.shooter.autoAlign = false
      Scheduler.cancel(shootCommand)
      robot.stopFeeding()
    })

    shooterController.circle.onTrue(instant {
      robot.shooter.autoAlign = false
      Scheduler.cancel(shootCommand)
      robot.shooter.stopShooter()
    })

    shooterController.rightStickY.isUnder(-0.2).and(shooterController.share.negate()).onTrue(instant {
      robot.shooter.engageBlocker()
    })

    shooterController.rightStickY.isOver(0.2).and(shooterController.share.negate()).onTrue(instant {
      robot.shooter.disengageBlocker()
    })

    shooterController.rightStickY.isUnder(-0.2).and(shooterController.share).onTrue(instant {
      robot.shooter.decrementBlockerEngaged()
    })

    shooterController.rightStickY.isOver(0.2).and(shooterController.share).onTrue(instant {
      robot.shooter.incrementBlockerEngaged()
    })

    shooterController.dpadUp.onTrue(instant {
      robot.shooter.changeShooterVelocity(100.0.rpm)
    })
    shooterController.dpadDown.onTrue(instant {
      robot.shooter.changeShooterVelocity((-100.0).rpm)
    })

    shooterController.leftBumper.onTrue(instant {
      robot.shooter.offsetTurretAlignmentLeft()
    })
    shooterController.rightBumper.onTrue(instant {
      robot.shooter.offsetTurretAlignmentRight()
    })

    // Fail-safe shooter position
    shooterController.triangle.and(shooterController.share).onTrue(instant {
      robot.shooter.autoAlign = false
      robot.shooter.setTurretAngle(0.0.degrees)
      robot.shooter.setShooterVelocity(2300.0.rpm)
    })
    // endregion * Shooter *

    when (RobotData.allianceColor) {
      AllianceColor.Red -> robot.shooter.hivePosition = HivePosition.RedAudience
      AllianceColor.Blue -> robot.shooter.hivePosition = HivePosition.BlueNonAudience
      else -> {}
    }
    robot.shooter.poseSupplier = { if (PedroConstants.poseUsable(follower)) follower.pose() else null }
    robot.shooter.velocitySupplier = { follower.velocity() }
    timingRunId = System.nanoTime()
    if (shotTraceEnabled) {
      val trace = MovingShotTrace(timingRunId)
      shotTrace = trace
      robot.shooter.shotTraceObserver = { rpm, turretRadians ->
        val now = System.nanoTime()
        val poseUsable = PedroConstants.poseUsable(follower)
        trace.record(now, if (poseUsable) follower.pose() else null,
          if (poseUsable) follower.velocity() else null, turretRadians, rpm, robot.shotFeedCommandActive)
      }
    }
    RobotLog.ii("BioBuzzBlazeTiming", "event=start run=$timingRunId profile=${profile.name}")

//    // Move hood to default position
//    robot.shooter.setHoodPosition()
  }

  private fun canFeedShot(): Boolean = !robot.shooter.autoAlign || PedroConstants.poseUsable(follower)

  private fun saveShotTrace() {
    val trace = shotTrace ?: return
    shotTrace = null
    val directory = if (hardwareMap.appContext == null) File("build/sim-calibration") else AppUtil.ROBOT_DATA_DIR
    try {
      RobotLog.ii("BioBuzzMovingShot", "Trace saved to %s", trace.save(directory).absolutePath)
    } catch (failure: IOException) {
      RobotLog.ee("BioBuzzMovingShot", "Could not save trace. %s", failure.message)
    }
  }

  override fun periodic() {
    // Drive first so telemetry and turret work do not delay the current input.
    val submittedAt = System.nanoTime()
    val inputTimestamp = gamepad1.timestamp
    if (inputTimestamp != 0L && inputTimestamp != lastGamepadTimestamp) {
      gamepadUpdates++
      lastGamepadTimestamp = inputTimestamp
    }
    val fast = fastTeleop
    fast?.refresh()
    val fastShooter = robot.shooter.nativeTeleop
    if (timingWindow == 0L) {
      timingWindow = submittedAt
      lastShooterUpdates = fastShooter?.shooterSamples() ?: robot.shooter.shooterPidUpdates
      lastPoseSamples = fast?.poseSamples() ?: 0L
    }
    if (previousDrive != 0L) longestPeriod = maxOf(longestPeriod, submittedAt - previousDrive)
    previousDrive = submittedAt
    var heading = follower.pose().heading()
    if (RobotData.allianceColor == AllianceColor.Blue) {
      heading = (heading + Math.PI) % (Math.PI * 2)
    }
    val powers = ManualDrive.fieldCentric(
      -gamepad1.left_stick_y.toDouble(), // Forward
      -gamepad1.left_stick_x.toDouble(), // Strafe
      (gamepad1.left_trigger -gamepad1.right_trigger).toDouble(), // Turn
      heading
    )
    follower.manual(powers)
    follower.update()
    longestSubmission = maxOf(longestSubmission, System.nanoTime() - submittedAt)
    driveUpdates++

    // Manual turret control
    val rightTrigger = shooterController.rightTrigger.value.coerceIn(0.0, 1.0)
    val leftTrigger = shooterController.leftTrigger.value.coerceIn(0.0, 1.0)

    val turretInput = rightTrigger - leftTrigger

    val zeroingWithRightTrigger = gamepad2.share && rightTrigger > 0.02
    val manualTurretActive =
      !gamepad2.ps && !gamepad2.options && !zeroingWithRightTrigger && (rightTrigger > 0.02 || leftTrigger > 0.02)

    if (manualTurretActive) {
      // Deadband to prevent accidental movement
      val deadband = 0.1

      // Rescale input after deadband
      val adjustedInput = when {
        turretInput > deadband -> (turretInput - deadband) / (1.0 - deadband)
        turretInput < -deadband -> (turretInput + deadband) / (1.0 - deadband)
        else -> 0.0
      }

      // Limit maximum manual power
      val turretPower = adjustedInput * 0.5

      robot.shooter.setTurretPower(turretPower)

    } else if (manualTurretWasActive) {
      // Stop turret when triggers are released
      robot.shooter.setTurretPower(0.0)
    }

    manualTurretWasActive = manualTurretActive

    val now = System.nanoTime()
    if (now < nextTelemetry) return
    nextTelemetry = now + 100_000_000L
    val window = now - timingWindow
    if (window >= 1_000_000_000L) {
      driveRate = driveUpdates * 1e9 / window
      gamepadRate = gamepadUpdates * 1e9 / window
      gamepadUpdates = 0
      val shooterUpdates = fastShooter?.shooterSamples() ?: robot.shooter.shooterPidUpdates
      if (fast != null) {
        val samples = fast.poseSamples()
        poseRate = (samples - lastPoseSamples) * 1e9 / window
        lastPoseSamples = samples
      }
      shooterRate = (shooterUpdates - lastShooterUpdates) * 1e9 / window
      lastShooterUpdates = shooterUpdates
      lastLongestPeriod = longestPeriod
      lastLongestSubmission = longestSubmission
      if (fast != null) {
        fast.reportTiming(timingRunId, profile.name, driveRate, gamepadRate, poseRate, shooterRate,
          longestPeriod, longestSubmission)
      } else {
        RobotLog.ii("BioBuzzBlazeTiming", String.format(Locale.ROOT,
          "event=sample run=%d profile=%s pose_backend=sdk shooter_backend=sdk drive_hz=%.1f gamepad_hz=%.1f shooter_hz=%.1f drive_peak_us=%d submit_peak_us=%d",
          timingRunId, profile.name, driveRate, gamepadRate, shooterRate, longestPeriod / 1_000,
          longestSubmission / 1_000))
      }
      timingWindow = now
      driveUpdates = 0
      longestPeriod = 0L
      longestSubmission = 0L
    }
    telemetry.addData("Drive rate (Hz)", "%.1f", driveRate)
    telemetry.addData("Observed gamepad updates (Hz)", "%.1f", gamepadRate)
    if (!canFeedShot()) telemetry.addData("Auto-aim", "Paused. Press shoot again after Pinpoint recovers.")
    if (robot.shooter.turretReferenceLost) {
      telemetry.addData("Turret feedback", "Reset turret zero at a known heading before automatic aiming.")
    } else if (!robot.shooter.turretFeedbackAllowsFeed()) {
      telemetry.addData("Turret feedback", "Paused. Check the encoder and press shoot again when ready.")
    }
    if (!robot.shooter.movingShotAllowsFeed()) {
      telemetry.addData("Moving shot", "No valid intercept. Check flywheel speed or slow down, then press shoot again.")
    }
    if (fast != null) {
      telemetry.addData("Native Pinpoint samples (Hz)", "%.1f", poseRate)
      telemetry.addData("Pinpoint status", if (fast.poseIsFresh()) "fresh" else "waiting/stale")
    }
    telemetry.addData("Shooter PID backend", if (fastShooter != null) "Native bulk read" else "SDK loop")
    telemetry.addData("Shooter PID rate (Hz)", "%.1f", shooterRate)
    telemetry.addData("Longest drive period (ms)", "%.2f", lastLongestPeriod / 1e6)
    telemetry.addData("Longest input-to-submit (ms)", "%.2f", lastLongestSubmission / 1e6)
    telemetry.addData("Robot X", follower.pose().x())
    telemetry.addData("Robot Y", follower.pose().y())
    telemetry.addData("Robot Heading", Math.toDegrees(follower.pose().heading()))
    telemetry.addData("Shooter power: ", fastShooter?.shooterPower() ?: robot.shooter.shooterMotor1.throttle)
    telemetry.addData("Shooter rpm: ", fastShooter?.shooterRpm() ?: robot.shooter.shooterMotor1.encoderVelocity.into(RotationsPerMinute))
  }
}
