package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import java.io.File
import java.io.IOException

/** Keeps storage I/O out of the active Teleop loop. */
internal class MovingShotTrace(private val startedAt: Long) {
  private companion object {
    const val SAMPLE_INTERVAL_NS = 10_000_000L
    const val MAX_CAPTURE_NS = 150_000_000_000L
  }

  private data class Sample(
    val elapsedSeconds: Double,
    val pose: Pose?,
    val velocity: Velocity?,
    val bearingDegrees: Double?,
    val flywheelRpm: Double?,
    val feeding: Boolean,
  )

  private val samples = ArrayList<Sample>()
  private var nextSampleAt = startedAt

  fun record(now: Long, pose: Pose?, velocity: Velocity?, turretRadians: Double?, rpm: Double?, feeding: Boolean) {
    val elapsed = now - startedAt
    if (now - nextSampleAt < 0 || elapsed > MAX_CAPTURE_NS) return
    nextSampleAt = now + SAMPLE_INTERVAL_NS
    val bearing = if (pose != null && turretRadians != null) {
      Math.IEEEremainder(Math.toDegrees(pose.heading() - turretRadians), 360.0)
    } else null
    samples.add(Sample(elapsed * 1e-9, pose, velocity, bearing, rpm, feeding))
  }

  fun save(directory: File): File {
    if (!directory.isDirectory && !directory.mkdirs() && !directory.isDirectory) {
      throw IOException("Could not create trace directory ${directory.absolutePath}")
    }
    val file = File.createTempFile("MovingShot_", ".csv", directory)
    try {
      file.bufferedWriter().use { writer ->
        writer.appendLine(
          "time_seconds,pose_usable,field_x_inches,field_y_inches,chassis_heading_degrees," +
            "field_vx_inches_per_second,field_vy_inches_per_second,chassis_omega_radians_per_second," +
            "turret_bearing_degrees,flywheel_rpm,feed_command_active"
        )
        for (sample in samples) {
          writer.appendLine(listOf(
            sample.elapsedSeconds.toString(),
            if (sample.pose != null) "1" else "0",
            csvNumber(sample.pose?.x()), csvNumber(sample.pose?.y()),
            csvNumber(sample.pose?.heading()?.let(Math::toDegrees)),
            csvNumber(sample.velocity?.vx), csvNumber(sample.velocity?.vy), csvNumber(sample.velocity?.omega),
            csvNumber(sample.bearingDegrees), csvNumber(sample.flywheelRpm),
            if (sample.feeding) "1" else "0",
          ).joinToString(","))
        }
      }
    } catch (failure: IOException) {
      if (!file.delete()) failure.addSuppressed(IOException("Could not remove incomplete trace ${file.absolutePath}"))
      throw failure
    }
    return file
  }

  private fun csvNumber(value: Double?): String = value?.takeIf { it.isFinite() }?.toString().orEmpty()
}
