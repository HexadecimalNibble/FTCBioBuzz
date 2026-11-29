package org.firstinspires.ftc.teamcode.robot

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.teamcode.StopActions
import java.io.Writer
import java.util.Locale
import java.util.function.BooleanSupplier
import java.util.function.DoubleSupplier
import java.util.function.LongSupplier

/** Captures an unloaded flywheel spin-up and coast-down with FLOAT selected. */
object FlywheelCharacterization {
  const val POWER = 0.5
  const val POWERED_SECONDS = 1.5
  const val COAST_SECONDS = 2.0
  const val SAMPLE_INTERVAL_MS = 10L

  private enum class Phase(val label: String, val power: Double, val seconds: Double) {
    POWERED("powered", POWER, POWERED_SECONDS),
    COASTING("coasting", 0.0, COAST_SECONDS),
  }

  @JvmStatic
  fun record(
    motor: DcMotorEx,
    voltage: DoubleSupplier,
    nanoTime: LongSupplier,
    isActive: BooleanSupplier,
    advanceSample: Runnable,
    writer: Writer,
  ): Boolean {
    val previousMode = motor.mode
    val previousZeroPower = motor.zeroPowerBehavior
    try {
      motor.power = 0.0
      motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
      motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
      writer.write("record_type,elapsed_seconds,axis,phase,phase_elapsed_seconds,command_power," +
        "phase_duration_seconds,velocity,velocity_unit,battery_voltage\n")
      val runStart = nanoTime.asLong
      for (phase in Phase.entries) {
        if (!isActive.asBoolean) return false
        val phaseStart = nanoTime.asLong
        motor.power = phase.power
        var elapsed: Double
        do {
          if (!isActive.asBoolean) return false
          val rpm = motor.velocity * 60 / Shooter.FLYWHEEL_ENCODER_TICKS_PER_REV
          val now = nanoTime.asLong
          elapsed = (now - phaseStart) / 1e9
          writer.write(String.format(Locale.ROOT,
            "sample,%.9f,Flywheel,%s,%.9f,%.3f,%.3f,%.6f,rpm,%.6f\n",
            (now - runStart) / 1e9, phase.label, elapsed, phase.power, phase.seconds, rpm, voltage.asDouble))
          if (elapsed < phase.seconds) advanceSample.run()
        } while (elapsed < phase.seconds)
      }
      writer.flush()
      return true
    } finally {
      StopActions.runAll(
        { motor.power = 0.0 },
        { motor.mode = previousMode },
        { if (previousZeroPower != DcMotor.ZeroPowerBehavior.UNKNOWN) motor.zeroPowerBehavior = previousZeroPower },
      )
    }
  }
}
