package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import dev.nextftc.robot.opmode.BulkReadHook
import dev.nextftc.robot.opmode.NextAutonomous
import dev.nextftc.robot.opmode.NextOpMode
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.RobotData
import org.firstinspires.ftc.teamcode.pedro.PedroConstants
import org.firstinspires.ftc.teamcode.robot.BiobuzzRobot

enum class RobotAuto {
  HiveUp,
  HiveDown,
}

@NextAutonomous("Biobuzz Auto", preselectTeleop = "Biobuzz Teleop")
class Auto(val robot: BiobuzzRobot) : NextOpMode(robot, BulkReadHook), HexOpMode {
  var selectedAutoIndex = 0
  val follower = PedroConstants.create(hardwareMap, true)

  lateinit var auto: AutoProgram
  var autoCreated: Boolean = false
  lateinit var autoCommand: Command

  init {
    // Set telemetry display format to HTML for cooler setup menu
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML)
    RobotData.allianceColor = null
    RobotData.auto = null
  }

  fun checkAndSetAllianceInfo() {
    // If options pressed at any time, reset alliance info
    if (gamepad1.options) {
      RobotData.allianceColor = null
      RobotData.auto = null
    }

    // Set alliance color if not previously set
    if (RobotData.allianceColor == null) {
      setAllianceColor(gamepad1, telemetry)
    } else if (RobotData.auto == null) {
      telemetry.addLine("<big><b>Select an auto</b></big>")
      for (auto in RobotAuto.entries) {
        telemetry.addLine("[${if (auto.ordinal == selectedAutoIndex) "x" else ""}] ${auto.name}")
      }

      if (gamepad1.leftBumperWasPressed() || gamepad1.dpadUpWasPressed()) {
        selectedAutoIndex = if (selectedAutoIndex > 0) selectedAutoIndex - 1 else 0
      } else if (gamepad1.rightBumperWasPressed() || gamepad1.dpadDownWasPressed()) {
        selectedAutoIndex = if (selectedAutoIndex < RobotAuto.entries.size - 1) selectedAutoIndex + 1 else RobotAuto.entries.size - 1
      } else if (gamepad1.crossWasPressed()) {
        RobotData.auto = RobotAuto.entries[selectedAutoIndex]
      }
    } else if (!autoCreated) {
      auto = when (RobotData.auto) {
        RobotAuto.HiveUp -> {
          HiveUpAuto(follower, RobotData.allianceColor!!, robot)
        }

        else -> {
          HiveDownAuto(follower, RobotData.allianceColor!!, robot)
        }
      }

      // Create selected auto
      autoCommand = auto.createAuto()

      // Move initial mechanisms and reset stuff
      robot.shooter.initSystem()

      robot.intake.retractFlowerIntake()
      robot.shooter.engageBlocker()
      robot.shooter.resetTurretAngle()

      telemetry.addLine("<big><b>Ready to start</b></big>")
      autoCreated = true
    }

    telemetry.update()
  }

  override fun disabledPeriodic() {
    checkAndSetAllianceInfo()
  }

  override fun end() {
    PedroConstants.endBlaze(follower)
  }

  override fun start() {
    // Reset telemetry display format
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC)

    check(autoCreated && ::autoCommand.isInitialized) {
      "Autonomous was not initialized. Select an alliance and auto first."
    }

    PedroConstants.startBlaze(follower)
    Scheduler.schedule(autoCommand)

    println("Command scheduled: ${Scheduler.isScheduled(autoCommand)}")
  }
}
