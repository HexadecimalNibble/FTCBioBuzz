package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.AllianceColor
import org.firstinspires.ftc.teamcode.BuildConfig
import org.firstinspires.ftc.teamcode.pathing.ParkTiming
import org.firstinspires.ftc.teamcode.pedro.PedroConstants
import java.util.Locale

@Autonomous(name = "Pedro Park Benchmark", group = "Tuning")
class PedroParkBenchmark : LinearOpMode() {
  override fun runOpMode() {
    val timing = ParkTiming()
    val follower = PedroConstants.create(hardwareMap, true, timing)
    var useRust = true
    val blue = HiveUpPark(AllianceColor.Blue)
    val red = HiveUpPark(AllianceColor.Red)
    var route = blue
    var alliance = AllianceColor.Blue
    while (opModeInInit()) {
      if (gamepad1.dpad_left) useRust = false
      if (gamepad1.dpad_right) useRust = true
      if (gamepad1.dpad_up) alliance = AllianceColor.Blue
      if (gamepad1.dpad_down) alliance = AllianceColor.Red
      route = if (alliance == AllianceColor.Blue) blue else red
      val pose = route.start
      telemetry.addData("Projection (left Java, right Rust)", if (useRust) "Rust" else "Java")
      telemetry.addData("Alliance (up Blue, down Red)", alliance)
      telemetry.addData("Drivetrain I/O", if (BuildConfig.PEDRO_BLAZE) "Blaze" else "SDK")
      telemetry.addData("Place robot center (in) and heading (deg)",
        String.format(Locale.ROOT, "%.2f, %.2f, %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading())))
      telemetry.addLine("START runs only the HiveUp park curve.")
      telemetry.update()
      sleep(50)
    }
    if (isStopRequested) return

    val path = route.path(useRust, timing)
    follower.setPose(route.start)
    var completed = false
    try {
      PedroConstants.startBlaze(follower)
      follower.follow(path)
      timing.begin(path.endPose(), route.configuration(path, useRust, "park_only"))
      val started = System.nanoTime()
      while (opModeIsActive() && System.nanoTime() - started < 8_000_000_000L) {
        val update = timing.beginUpdate()
        follower.update()
        timing.endUpdate(update)
        if (follower.atParametricEnd()) {
          completed = true
          break
        }
      }
    } finally {
      timing.finish(follower.pose(), completed)
      try {
        follower.stop()
        follower.drivetrain.stop()
      } finally {
        try {
          PedroConstants.endBlaze(follower)
        } finally {
          timing.report()
        }
      }
    }

    while (opModeIsActive()) {
      timing.display(telemetry)
      telemetry.addLine("Press STOP, reposition, then INIT for another run.")
      telemetry.update()
      sleep(200)
    }
  }
}
