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

class BiobuzzRobot : NextRobot {
  val intake: Intake = Intake()
  val transfer: Transfer = Transfer()
  val shooter: Shooter = Shooter()

  override val mechanisms = setOf(intake, transfer, shooter)

  fun autoIntake(): Command = command {
    try {
      shooter.engageBlocker()
      transfer.startTransfer()
      intake.startIntake()
      transfer.resetCounter()
      transfer.setTransferLEDColor(NextRGBIndicator.Color.RED)
      wait(0.25)
      await(race(
        waitForIvyCondition { transfer.getNumBallsCounted() > 3 },
        sequential(
          waitForIvyCondition { transfer.getNumBallsCounted() == 3 },
          instant { transfer.stopTransfer() },
          intake.waitForContinuousDistanceSensorDetection(250.0.milliseconds)
        ),
        intake.waitForContinuousDistanceSensorDetection(750.0.milliseconds),
        waitForIvyCondition { intake.intakeMotorOverCurrent() }
      ))
    } finally {
      stopFeeding()
      transfer.setTransferLEDColor(NextRGBIndicator.Color.GREEN)
    }
  }.requiring(intake, transfer)

  fun autoShoot(canFeed: () -> Boolean = { true }): Command = command {
    if (!canFeed()) return@command
    try {
      shooter.disengageBlocker()
      intake.startIntake()
      transfer.startTransfer()
      val end = System.nanoTime() + 1_000_000_000L
      waitUntil { !canFeed() || System.nanoTime() - end >= 0L }
      if (canFeed()) transfer.setTransferLEDColor(NextRGBIndicator.Color.RED)
    } finally {
      stopFeeding()
    }
  }.requiring(shooter, intake, transfer)

  fun stopFeeding() {
    StopActions.runAll(intake::stopIntake, transfer::stopTransfer, shooter::engageBlocker)
  }

  fun finishOpMode() {
    StopActions.runAll(shooter::stopControl, ::stopFeeding)
  }
}
