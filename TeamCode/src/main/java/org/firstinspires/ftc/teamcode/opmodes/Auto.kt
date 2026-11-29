package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import dev.nextftc.robot.opmode.BulkReadHook
import dev.nextftc.robot.opmode.NextAutonomous
import dev.nextftc.robot.opmode.NextOpMode
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.RobotData
import org.firstinspires.ftc.teamcode.pathing.ParkTiming
import org.firstinspires.ftc.teamcode.pedro.PedroConstants
import org.firstinspires.ftc.teamcode.robot.BiobuzzRobot

enum class RobotAuto {
  HiveUp,
  HiveDown,
}

@NextAutonomous("Biobuzz Auto", preselectTeleop = "Biobuzz Teleop")
class Auto(val robot: BiobuzzRobot) : NextOpMode(robot, BulkReadHook), HexOpMode {
  var selectedAutoIndex = 0
  private val parkTiming = ParkTiming()
  private var useRustProjection = true
  val follower = PedroConstants.create(hardwareMap, true, parkTiming)

  private var autoCommand: Command? = null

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
      autoCommand = null
    }

    // Set alliance color if not previously set
    if (RobotData.allianceColor == null) {
      setAllianceColor(gamepad1, telemetry)
    } else if (RobotData.auto == null) {
      if (gamepad1.dpadLeftWasPressed()) useRustProjection = false
      if (gamepad1.dpadRightWasPressed()) useRustProjection = true
      telemetry.addLine("<big><b>Select an auto</b></big>")
      telemetry.addData("HiveUp projection (D-pad left Java, right Rust)",
        if (useRustProjection) "Rust" else "Java")
      for (auto in RobotAuto.entries) {
        telemetry.addLine("[${if (auto.ordinal == selectedAutoIndex) "x" else ""}] ${auto.name}")
      }

      if (gamepad1.leftBumperWasPressed() || gamepad1.dpadUpWasPressed()) {
        selectedAutoIndex = if (selectedAutoIndex > 0) selectedAutoIndex - 1 else 0
      } else if (gamepad1.rightBumperWasPressed() || gamepad1.dpadDownWasPressed()) {
        selectedAutoIndex = if (selectedAutoIndex < RobotAuto.entries.size - 1) selectedAutoIndex + 1 else RobotAuto.entries.size - 1
      } else if (gamepad1.crossWasPressed()) {
        RobotData.auto = RobotAuto.entries[selectedAutoIndex]
        prepareAuto()
      }
    }
    if (autoCommand != null) telemetry.addLine("<big><b>Ready to start</b></big>")
    telemetry.update()
  }

  private fun prepareAuto(): Command? {
    val alliance = RobotData.allianceColor ?: return null
    val program = when (RobotData.auto ?: return null) {
      RobotAuto.HiveUp -> HiveUpAuto(follower, alliance, robot, useRustProjection, parkTiming)
      RobotAuto.HiveDown -> HiveDownAuto(follower, alliance, robot)
    }
    robot.shooter.initSystem()
    robot.intake.retractFlowerIntake()
    robot.shooter.engageBlocker()
    robot.shooter.resetTurretAngle()
    return program.createAuto().also { autoCommand = it }
  }

  override fun disabledPeriodic() {
    checkAndSetAllianceInfo()
  }

  override fun end() {
    parkTiming.finish(follower.pose(), false)
    try {
      robot.finishOpMode()
    } finally {
      try {
        PedroConstants.endBlaze(follower)
      } finally {
        parkTiming.report()
      }
    }
  }

  override fun start() {
    if (Thread.currentThread().isInterrupted) return
    // Reset telemetry display format
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC)

    val command = autoCommand ?: checkNotNull(prepareAuto()) {
      "Autonomous was not initialized. Select an alliance and auto first."
    }
    PedroConstants.startBlaze(follower)
    Scheduler.schedule(command)
  }
}
