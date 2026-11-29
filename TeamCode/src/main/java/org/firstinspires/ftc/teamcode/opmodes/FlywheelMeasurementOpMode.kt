package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.robot.FlywheelCharacterization
import java.io.File
import java.io.IOException

@TeleOp(name = "Flywheel Measurement", group = "Tuning")
class FlywheelMeasurementOpMode : LinearOpMode() {
  override fun runOpMode() {
    val motor = hardwareMap.get(DcMotorEx::class.java, "ShooterMotor1")
    val battery = hardwareMap.voltageSensor.firstOrNull()
    var loaded = false
    while (opModeInInit()) {
      if (gamepad1.dpad_left) loaded = false
      if (gamepad1.dpad_right) loaded = true
      telemetry.addData("Test (D-pad left/right)", if (loaded) "Loaded" else "Unloaded")
      if (loaded) {
        telemetry.addLine("Aim into a clear catcher and stage one ball. Hold gamepad 1 right bumper through the test.")
      } else {
        telemetry.addLine("Unload all balls before pressing START.")
      }
      telemetry.update()
      idle()
    }
    if (!opModeIsActive()) return
    if (loaded && !gamepad1.right_bumper) {
      displayResult("Loaded test requires holding gamepad 1 right bumper at START.")
      return
    }

    val directory = AppUtil.ROBOT_DATA_DIR
    val file = try {
      if (!directory.isDirectory && !directory.mkdirs()) {
        throw IOException("Could not create log directory ${directory.absolutePath}")
      }
      File.createTempFile(if (loaded) "FlywheelLoaded_" else "Flywheel_", ".csv", directory)
    } catch (failure: IOException) {
      telemetry.addData("Could not create flywheel log", failure.message)
      telemetry.update()
      return
    }
    val feed = if (loaded) FlywheelCharacterization.LoadedFeed(
      hardwareMap.get(DcMotorEx::class.java, "IntakeMotor"),
      hardwareMap.get(DcMotorEx::class.java, "TransferMotor"),
      hardwareMap.get(Servo::class.java, "BlockerServo"),
      System::nanoTime,
    ) else null
    val completed = file.bufferedWriter().use { writer ->
      FlywheelCharacterization.record(
        motor, { battery?.voltage ?: Double.NaN }, System::nanoTime,
        { opModeIsActive() && (!loaded || gamepad1.right_bumper) },
        { sleep(FlywheelCharacterization.SAMPLE_INTERVAL_MS) }, writer, feed,
      )
    }
    displayResult(
      if (completed) "Log file: ${file.absolutePath}"
      else "Measurement interrupted. Partial log: ${file.absolutePath}"
    )
  }

  private fun displayResult(message: String) {
    telemetry.addLine(message)
    telemetry.update()
    while (opModeIsActive()) idle()
  }
}
