package org.firstinspires.ftc.teamcode.robot

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil as waitForIvyCondition
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import dev.nextftc.hardware.actuators.NextRGBIndicator
import dev.nextftc.robot.NextRobot
import dev.nextftc.robot.coroutine.command
import dev.nextftc.units.milliseconds
import org.firstinspires.ftc.teamcode.StopActions

internal const val TRANSPORT_STARTUP_GRACE_NS = 250_000_000L

class BiobuzzRobot : NextRobot {
  val intake: Intake = Intake()
  val transfer: Transfer = Transfer()
  val shooter: Shooter = Shooter()
  internal var shotFeedCommandActive = false
    private set

  override val mechanisms = setOf(intake, transfer, shooter)

  fun autoIntake(): Command = command {
    try {
      shooter.engageBlocker()
      transfer.startTransfer()
      intake.startIntake()
      transfer.resetCounter()
      transfer.setTransferLEDColor(NextRGBIndicator.Color.RED)
      wait(TRANSPORT_STARTUP_GRACE_NS / 1_000_000_000.0)
      await(race(
        waitForIvyCondition { transfer.getNumBallsCounted() > 3 },
        sequential(
          waitForIvyCondition { transfer.getNumBallsCounted() == 3 },
          instant { transfer.stopTransfer() },
          intake.waitForContinuousDistanceSensorDetection(250.0.milliseconds)
        ),
        intake.waitForContinuousDistanceSensorDetection(750.0.milliseconds),
        waitForIvyCondition { transportOverCurrent() }
      ))
    } finally {
      stopFeeding()
      transfer.setTransferLEDColor(NextRGBIndicator.Color.GREEN)
    }
  }.requiring(intake, transfer)

  fun autoShoot(canFeed: () -> Boolean = { true }): Command = command {
    fun feedAllowed() = canFeed() && shooter.turretFeedbackAllowsFeed() && shooter.movingShotAllowsFeed()
    if (!feedAllowed()) return@command
    try {
      shooter.disengageBlocker()
      intake.startIntake()
      transfer.startTransfer()
      shotFeedCommandActive = true
      val started = System.nanoTime()
      var overCurrent = false
      waitUntil {
        if (!feedAllowed()) return@waitUntil true
        val elapsed = System.nanoTime() - started
        overCurrent = elapsed >= TRANSPORT_STARTUP_GRACE_NS && transportOverCurrent()
        overCurrent || elapsed >= 1_000_000_000L
      }
      if (!overCurrent && feedAllowed()) transfer.setTransferLEDColor(NextRGBIndicator.Color.RED)
    } finally {
      stopFeeding()
    }
  }.requiring(shooter, intake, transfer)

  private fun transportOverCurrent(): Boolean =
    intake.intakeMotorOverCurrent() || (transfer.transferMotorRunning && transfer.transferMotorOverCurrent())

  fun stopFeeding() {
    shotFeedCommandActive = false
    StopActions.runAll(intake::stopIntake, transfer::stopTransfer, shooter::engageBlocker)
  }

  fun finishOpMode() {
    StopActions.runAll(shooter::stopControl, ::stopFeeding)
  }
}
