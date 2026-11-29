package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.Follower
import com.pedropathing.math.Twist
import java.io.Writer
import java.util.Locale
import java.util.function.BooleanSupplier
import java.util.function.DoubleSupplier
import java.util.function.LongSupplier
import kotlin.math.abs

/** Runs the same open-loop drive and brake measurements on the Control Hub and desktop. */
object DriveCharacterization {
    const val POWER = 1.0
    const val POWERED_SECONDS = 1.5
    const val BRAKING_SECONDS = 0.75
    const val SAMPLE_INTERVAL_MS = 10L

    enum class Axis(val label: String, val unit: String) {
        FORWARD("Forward (+X)", "in/s"),
        STRAFE("Strafe left (+Y)", "in/s"),
        TURN("Turn (+yaw)", "rad/s");

        internal fun powers() = when (this) {
            FORWARD -> DrivePowers(POWER, 0.0, 0.0)
            STRAFE -> DrivePowers(0.0, POWER, 0.0)
            TURN -> DrivePowers(0.0, 0.0, POWER)
        }

        internal fun velocity(twist: Twist) = when (this) {
            FORWARD -> twist.vx
            STRAFE -> twist.vy
            TURN -> twist.omega
        }
    }

    private enum class Phase(val label: String, val seconds: Double, val power: Double) {
        POWERED("powered", POWERED_SECONDS, POWER),
        BRAKING("braking", BRAKING_SECONDS, 0.0)
    }

    private val columns = listOf(
        "record_type", "sample", "elapsed_seconds", "dt_seconds", "axis",
        "velocity_inches_per_second", "acceleration_inches_per_second_squared",
        "average_signed_acceleration", "average_absolute_acceleration", "peak_absolute_acceleration",
        "net_acceleration", "start_velocity", "end_velocity", "valid_acceleration_samples",
        "localizer_debug", "phase", "phase_elapsed_seconds", "command_power",
        "phase_duration_seconds", "velocity", "velocity_unit", "battery_voltage"
    )

    @JvmStatic
    fun record(
        follower: Follower,
        axis: Axis,
        voltage: DoubleSupplier,
        nanoTime: LongSupplier,
        isActive: BooleanSupplier,
        advanceSample: Runnable,
        writer: Writer,
    ): Boolean {
        val localizer = follower.localizer
        val drivetrain = follower.drivetrain
        val summaries = mutableListOf<Map<String, String>>()
        var sampleNumber = 0

        try {
            write(writer, columns)
            localizer.update()
            writeRow(writer, row("metadata", axis, localizer.debug()))
            writer.flush()
            val runStart = nanoTime.asLong
            for (phase in Phase.entries) {
                if (!isActive.asBoolean) return false
                val phaseStart = nanoTime.asLong
                val startVelocity = axis.velocity(localizer.twist())
                var lastTime = phaseStart
                var lastVelocity = startVelocity
                val accelerations = mutableListOf<Double>()
                if (phase == Phase.POWERED) drivetrain.drive(axis.powers(), false)
                else drivetrain.stop(true)

                var phaseElapsed: Double
                do {
                    if (!isActive.asBoolean) return false
                    localizer.update()
                    val now = nanoTime.asLong
                    phaseElapsed = (now - phaseStart) / 1e9
                    val dt = (now - lastTime) / 1e9
                    val velocity = axis.velocity(localizer.twist())
                    val acceleration = if (dt in 0.0001..0.100) {
                        ((velocity - lastVelocity) / dt).also { accelerations.add(it) }
                    } else null
                    val volts = voltage.asDouble
                    val sample = row("sample", axis, localizer.debug(), phase)
                    sample["sample"] = (++sampleNumber).toString()
                    sample["elapsed_seconds"] = number((now - runStart) / 1e9)
                    sample["dt_seconds"] = number(dt)
                    if (axis != Axis.TURN) {
                        sample["velocity_inches_per_second"] = number(velocity)
                        sample["acceleration_inches_per_second_squared"] = acceleration?.let(::number) ?: ""
                    }
                    sample["phase_elapsed_seconds"] = number(phaseElapsed)
                    sample["velocity"] = number(velocity)
                    sample["battery_voltage"] = number(volts)
                    writeRow(writer, sample)
                    lastTime = now
                    lastVelocity = velocity
                    if (phaseElapsed < phase.seconds) advanceSample.run()
                } while (phaseElapsed < phase.seconds)

                val summary = row(if (phase == Phase.POWERED) "summary" else "braking_summary",
                    axis, localizer.debug(), phase)
                val count = accelerations.size
                summary["average_signed_acceleration"] = number(if (count == 0) 0.0 else accelerations.average())
                summary["average_absolute_acceleration"] =
                    number(if (count == 0) 0.0 else accelerations.sumOf(::abs) / count)
                summary["peak_absolute_acceleration"] = number(accelerations.maxOfOrNull(::abs) ?: 0.0)
                summary["net_acceleration"] = number((lastVelocity - startVelocity) / phaseElapsed)
                summary["start_velocity"] = number(startVelocity)
                summary["end_velocity"] = number(lastVelocity)
                summary["valid_acceleration_samples"] = count.toString()
                summaries.add(summary)
            }
        } finally {
            // STOP and collection failures must also drop power immediately.
            drivetrain.stop(false)
        }
        summaries.forEach { writeRow(writer, it) }
        writer.flush()
        return true
    }

    private fun row(
        kind: String,
        axis: Axis,
        debug: Map<String, Any>,
        phase: Phase? = null,
    ): MutableMap<String, String> = mutableMapOf(
        "record_type" to kind, "axis" to axis.label, "velocity_unit" to axis.unit,
        "localizer_debug" to debug.entries.sortedBy { it.key }
            .joinToString("; ") { entry -> "${entry.key}=${entry.value}" }
    ).also {
        if (phase != null) {
            it["phase"] = phase.label
            it["command_power"] = number(phase.power)
            it["phase_duration_seconds"] = number(phase.seconds)
        }
    }

    private fun number(value: Double): String = String.format(Locale.ROOT, "%.9f", value)

    private fun writeRow(writer: Writer, row: Map<String, String>) {
        write(writer, columns.map { row[it].orEmpty() })
    }

    private fun write(writer: Writer, cells: List<String>) {
        writer.write(cells.joinToString(",") { "\"${it.replace("\"", "\"\"")}\"" })
        writer.write("\n")
    }
}
