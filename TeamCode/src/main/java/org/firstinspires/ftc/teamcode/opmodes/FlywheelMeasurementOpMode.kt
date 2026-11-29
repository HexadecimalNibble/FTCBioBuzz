package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.robot.FlywheelCharacterization
import java.io.File
import java.io.IOException

@TeleOp(name = "Flywheel Measurement", group = "Tuning")
class FlywheelMeasurementOpMode : LinearOpMode() {
  override fun runOpMode() {
    val motor = hardwareMap.get(DcMotorEx::class.java, "ShooterMotor1")
    val battery = hardwareMap.voltageSensor.firstOrNull()
    telemetry.addLine("Unload all balls and keep clear of the flywheel before pressing START.")
    telemetry.addData("Test", "%.0f%% power for %.2f s, then %.2f s coast",
      FlywheelCharacterization.POWER * 100, FlywheelCharacterization.POWERED_SECONDS,
      FlywheelCharacterization.COAST_SECONDS)
    telemetry.update()
    waitForStart()
    if (!opModeIsActive()) return

    val directory = AppUtil.ROBOT_DATA_DIR
    val file = try {
      if (!directory.isDirectory && !directory.mkdirs()) {
        throw IOException("Could not create log directory ${directory.absolutePath}")
      }
      File.createTempFile("Flywheel_", ".csv", directory)
    } catch (failure: IOException) {
      telemetry.addData("Could not create flywheel log", failure.message)
      telemetry.update()
      return
    }
    val completed = file.bufferedWriter().use { writer ->
      FlywheelCharacterization.record(
        motor, { battery?.voltage ?: Double.NaN }, System::nanoTime,
        ::opModeIsActive, { sleep(FlywheelCharacterization.SAMPLE_INTERVAL_MS) }, writer,
      )
    }
    if (!completed) return
    telemetry.addData("Log file", file.absolutePath)
    telemetry.update()
    while (opModeIsActive()) idle()
  }
}
