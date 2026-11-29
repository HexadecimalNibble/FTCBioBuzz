package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.pedro.DriveCharacterization
import org.firstinspires.ftc.teamcode.pedro.DriveCharacterization.Axis
import org.firstinspires.ftc.teamcode.pedro.PedroConstants
import java.io.File
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

@TeleOp(name = "Acceleration Measurement", group = "Tuning")
class AccelerationMeasurementOpMode : LinearOpMode() {
    override fun runOpMode() {
        val follower = PedroConstants.create(hardwareMap)
        val voltage = hardwareMap.voltageSensor.firstOrNull()
        var axis = Axis.FORWARD
        while (opModeInInit()) {
            axis = when {
                gamepad1.dpadLeftWasPressed() -> Axis.STRAFE
                gamepad1.dpadRightWasPressed() -> Axis.FORWARD
                gamepad1.dpadUpWasPressed() -> Axis.TURN
                else -> axis
            }
            telemetry.clearAll()
            telemetry.addLine("D-pad LEFT for strafe, RIGHT for forward, UP for turn.")
            telemetry.addData("Selected motion", axis.label)
            telemetry.addData("Power", "%.0f%%", DriveCharacterization.POWER * 100)
            telemetry.addData("Phase durations", "%.2f s powered, %.2f s braking",
                DriveCharacterization.POWERED_SECONDS, DriveCharacterization.BRAKING_SECONDS)
            telemetry.addLine("Clear enough space for the full motion before pressing START.")
            telemetry.update()
            idle()
        }
        waitForStart()
        if (!opModeIsActive()) return

        follower.setPose(Pose.zero())
        val file = try {
            createLogFile()
        } catch (failure: IOException) {
            telemetry.addData("Could not create acceleration log", failure.message)
            telemetry.update()
            return
        }

        val completed = file.bufferedWriter().use { writer ->
            DriveCharacterization.record(
                follower, axis, { voltage?.voltage ?: Double.NaN }, System::nanoTime,
                ::opModeIsActive, { sleep(DriveCharacterization.SAMPLE_INTERVAL_MS) }, writer,
            )
        }
        if (!completed) return

        telemetry.clearAll()
        telemetry.addLine("Measurement complete.")
        telemetry.addData("Motion", axis.label)
        telemetry.addData("Log file", file.name)
        telemetry.addData("Directory", file.parent)
        telemetry.update()
        while (opModeIsActive()) idle()
    }

    @Throws(IOException::class)
    private fun createLogFile(): File {
        val directory = AppUtil.ROBOT_DATA_DIR
        if (!directory.isDirectory && !directory.mkdirs()) {
            throw IOException("Could not create log directory ${directory.absolutePath}")
        }
        val timestamp = SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(Date())
        return File.createTempFile("Acceleration_${timestamp}_", ".csv", directory)
    }
}
