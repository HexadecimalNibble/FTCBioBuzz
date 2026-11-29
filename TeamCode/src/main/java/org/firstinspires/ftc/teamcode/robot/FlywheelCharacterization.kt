package org.firstinspires.ftc.teamcode.robot

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.StopActions
import java.io.Writer
import java.util.Locale
import java.util.function.BooleanSupplier
import java.util.function.DoubleSupplier
import java.util.function.LongSupplier

/** Captures flywheel spin-up, optional loaded recovery, and coast-down in FLOAT. */
object FlywheelCharacterization {
  const val POWER = 0.5
  const val POWERED_SECONDS = 1.5
  const val COAST_SECONDS = 2.0
  const val SAMPLE_INTERVAL_MS = 10L

  private enum class Phase(val label: String, val power: Double, val seconds: Double) {
    POWERED("powered", POWER, POWERED_SECONDS),
    FEEDING("feeding", POWER, 1.0),
    RECOVERY("recovery", POWER, 1.0),
    COASTING("coasting", 0.0, COAST_SECONDS),
  }

  class LoadedFeed(
    private val intake: DcMotorEx,
    private val transfer: DcMotorEx,
    private val blocker: Servo,
    private val nanoTime: LongSupplier,
  ) {
    private var feedStarted: Long? = null

    internal fun setFeeding(feeding: Boolean) {
      if (feeding) {
        blocker.position = Shooter.BLOCKER_RETRACTED_POSITION
        intake.power = 1.0
        transfer.power = 1.0
        feedStarted = nanoTime.asLong
      } else {
        feedStarted = null
        StopActions.runAll(
          { intake.power = 0.0 },
          { transfer.power = 0.0 },
          { blocker.position = Shooter.BLOCKER_ENGAGED_POSITION },
        )
      }
    }

    internal fun overCurrent(): Boolean {
      val started = feedStarted ?: return false
      return nanoTime.asLong - started >= TRANSPORT_STARTUP_GRACE_NS &&
        transfer.getCurrent(CurrentUnit.AMPS) > TRANSFER_CURRENT_LIMIT_AMPS
    }
  }

  @JvmStatic
  @JvmOverloads
  fun record(
    motor: DcMotorEx,
    voltage: DoubleSupplier,
    nanoTime: LongSupplier,
    isActive: BooleanSupplier,
    advanceSample: Runnable,
    writer: Writer,
    feed: LoadedFeed? = null,
  ): Boolean {
    val previousMode = motor.mode
    val previousZeroPower = motor.zeroPowerBehavior
    try {
      motor.power = 0.0
      motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
      motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
      feed?.setFeeding(false)
      writer.write("record_type,elapsed_seconds,axis,phase,phase_elapsed_seconds,command_power," +
        "phase_duration_seconds,velocity,velocity_unit,battery_voltage\n")
      val runStart = nanoTime.asLong
      val phases = if (feed == null) listOf(Phase.POWERED, Phase.COASTING) else Phase.entries
      for (phase in phases) {
        if (!isActive.asBoolean) return false
        motor.power = phase.power
        if (phase == Phase.FEEDING || phase == Phase.RECOVERY) {
          feed?.setFeeding(phase == Phase.FEEDING)
        }
        val phaseStart = nanoTime.asLong
        var elapsed: Double
        do {
          if (!isActive.asBoolean || feed?.overCurrent() == true) return false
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
        { feed?.setFeeding(false) },
        { motor.power = 0.0 },
        { motor.mode = previousMode },
        { if (previousZeroPower != DcMotor.ZeroPowerBehavior.UNKNOWN) motor.zeroPowerBehavior = previousZeroPower },
      )
    }
  }
}
