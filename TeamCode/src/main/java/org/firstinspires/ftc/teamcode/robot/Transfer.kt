package org.firstinspires.ftc.teamcode.robot
import com.qualcomm.robotcore.hardware.DcMotorEx
import dev.nextftc.hardware.RobotController
import dev.nextftc.hardware.util.LazyHardware
import dev.nextftc.hardware.actuators.NextMotor
import dev.nextftc.hardware.actuators.NextRGBIndicator
import dev.nextftc.robot.Mechanism
import dev.nextftc.units.amperes
import kotlin.math.abs
import kotlin.math.floor

internal const val TRANSFER_CURRENT_LIMIT_AMPS = 6.0

class Transfer : Mechanism {
  private val transferMotor = NextMotor("TransferMotor")

  private var lastCounterTicks = 0.0
  private val degPerTick = 360.0 / 8192
  private val counterDegThreshold = 80

  // Read the encoder without registering a second controller for the drive motor.
  private val counter by LazyHardware { RobotController.hardwareMap.get(DcMotorEx::class.java, "LFMotor") }

  private val backLED = NextRGBIndicator("BackLED")

  var transferMotorRunning = false
    private set

  init {
    transferMotor.currentAlert = TRANSFER_CURRENT_LIMIT_AMPS.amperes
  }

  // TODO: Prob can consolidate startTransfer() and reverseTransfer()
  fun startTransfer(power: Double = 1.0) {
    transferMotor.throttle = power
    transferMotorRunning = true
  }

  fun reverseTransfer(power: Double = -1.0) {
    transferMotor.throttle = power
    transferMotorRunning = true
  }

  fun stopTransfer() {
    transferMotor.throttle = 0.0
    transferMotor.update()
    transferMotorRunning = false
  }

  fun transferMotorOverCurrent() = transferMotor.isOverCurrent

  fun getCounterTicks() = counter.currentPosition.toDouble()

  fun resetCounter() {
    lastCounterTicks = getCounterTicks()
  }

  fun getNumBallsCounted(): Int {
    val totalDegrees = abs(getCounterTicks() - lastCounterTicks) * degPerTick
    val rotations = floor(totalDegrees / 120).toInt()
    return rotations + if ((totalDegrees % 120).toInt() > counterDegThreshold) 1 else 0
  }

  fun setTransferLEDColor(color: NextRGBIndicator.Color) = backLED.setColor(color)
}
