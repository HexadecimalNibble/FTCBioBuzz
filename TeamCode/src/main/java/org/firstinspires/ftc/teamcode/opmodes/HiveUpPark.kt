package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.PoseFactory
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator
import com.pedropathing.utils.Angle
import org.firstinspires.ftc.teamcode.AllianceColor
import org.firstinspires.ftc.teamcode.BioBuzzConstants
import org.firstinspires.ftc.teamcode.BuildConfig
import org.firstinspires.ftc.teamcode.pathing.ParkTiming
import org.firstinspires.ftc.teamcode.pathing.RustPaths

internal class HiveUpPark(private val alliance: AllianceColor) {
  val poses: PoseFactory = if (alliance == AllianceColor.Blue) {
    PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75)
  } else {
    PoseFactory.degrees()
  }

  val start = poses.of(10.0, BioBuzzConstants.robotWidth / 2, 180.0)
  private val control = poses.of(35.0, 50.0, 0.0)
  private val end = poses.of(13.0, 96.0, 0.0)

  fun path(useRust: Boolean, timing: ParkTiming): Path =
    RustPaths.curve(useRust, timing.projectionRecorder(), start, control, end)
      .heading(Interpolator.geometric { curve, t ->
        // Leave room for the chassis to turn after driving away from the wall.
        val blend = ((t - 0.05) / 0.13).coerceIn(0.0, 1.0)
        val easedBlend = blend * blend * (3.0 - 2.0 * blend)
        val tangent = curve.tangent(t).theta()
        Angle.normalize(start.heading() + Angle.error(start.heading(), tangent) * easedBlend)
      })

  fun configuration(path: Path, useRust: Boolean, scenario: String): String {
    val requested = if (useRust) "rust" else "java"
    val actual = if (RustPaths.usesRust(path)) "rust" else "java"
    val io = if (BuildConfig.PEDRO_BLAZE) "blaze" else "sdk"
    return "requested=$requested projection=$actual io=$io alliance=$alliance scenario=$scenario"
  }
}
