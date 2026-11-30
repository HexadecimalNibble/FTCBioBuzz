package org.firstinspires.ftc.teamcode.robot

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import dev.nextftc.control.feedback.PIDController
import dev.nextftc.hardware.actuators.NextFeedbackCRServo
import dev.nextftc.hardware.actuators.NextMotor
import dev.nextftc.hardware.actuators.NextServo
import dev.nextftc.hardware.sensors.NextAnalogInput
import dev.nextftc.robot.Mechanism
import dev.nextftc.units.Radians
import dev.nextftc.units.RotationsPerMinute
import dev.nextftc.units.degrees
import dev.nextftc.units.measuretypes.Angle
import dev.nextftc.units.measuretypes.AngularVelocity
import dev.nextftc.units.radians
import dev.nextftc.units.rpm
import dev.nextftc.units.volts
import org.firstinspires.ftc.teamcode.pedro.FastTeleop
import org.firstinspires.ftc.teamcode.StopActions
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.pow
import kotlin.math.sign
import kotlin.math.sin
import kotlin.math.sqrt

enum class HivePosition(val pose: Pose) {
  RedAudience(Pose(58.0, 54.0)),
  RedNonAudience(Pose(58.0, 86.0)),
  BlueAudience(Pose(84.0, 54.0)),
  BlueNonAudience(Pose(84.0, 86.0)),
}

@Configurable
class Shooter : Mechanism {
  companion object {
    const val FLYWHEEL_ENCODER_TICKS_PER_REV = 28.0
    const val BLOCKER_ENGAGED_POSITION = 0.24
    const val BLOCKER_RETRACTED_POSITION = 0.43
    private const val LEFT_TURRET_ENCODER_PEAK_VOLTS = 3.2633
    // Allow one millivolt for the ADC reading around the encoder's calibrated peak.
    private const val TURRET_ENCODER_MAX_RADIANS = 2 * PI * (1 + 0.001 / LEFT_TURRET_ENCODER_PEAK_VOLTS)

    @JvmField
    var shooterP = 0.005
    @JvmField
    var shooterD = 0.0
    @JvmField
    var shooterkV = 0.00024

    @JvmField
    var turretP = 0.4
    @JvmField
    var turretD = 0.025
    @JvmField
    var turretkS = 0.03

    @JvmField
    var turretAutoAlign = true
    @JvmField
    var shooterAutoAlign = true

    // https://www.desmos.com/calculator/z10no2pcxe
    @JvmField
    var shooterVelocity1 = 0.100715
    @JvmField
    var shooterVelocity2 = 1.77419
    @JvmField
    var shooterVelocity3 = 2288.48708

    // SOM settings
    @JvmField
    var shootOnMoveEnabled = false

    // Effective horizontal projectile velocity (in/s).
    @JvmField
    var projectileHorizontalSpeedInPerSec = 0.0
    // Set to the measured flywheel RPM for the speed above. Zero selects fixed-speed lead.
    @JvmField
    var projectileReferenceFlywheelRpm = 0.0
  }

  // region Turret Vars
  private val leftTurretServo =
    NextFeedbackCRServo(
      "LTurretServo",
      NextAnalogInput(
        "TurretServoEncoder1",
        maxVoltage = LEFT_TURRET_ENCODER_PEAK_VOLTS.volts
      )
    ).also {
      it.reverse()
    }

  private val rightTurretServo =
    NextFeedbackCRServo(
      "RTurretServo",
      NextAnalogInput("TurretServoEncoder2")
    ).also {
      it.reverse()
    }

  private val blockerServo = NextServo("BlockerServo")

  // Turret is 28 mm behind the wheel-base center, with intake at the front.
  // TODO: UPDATE
  private val turretFBOffsetIn = -28.0 / 25.4

  // Tracks continuous servo rotations across encoder wraparound.
  private var servoNumRotations = 0

  private var prevRawTurretAngle: Angle? = null

  var totalTurretAngle: Angle = 0.0.degrees
    private set

  private var servoOffsetAngle: Angle = 0.0.degrees

  // Used to wait for the encoder to stabilize during zeroing.
  private var turretZeroPending = false
  private var turretZeroCandidate: Angle? = null
  private var turretZeroStableSamples = 0
  private var turretFeedbackValid = false
  private var manualTurretCommanded = false
  private var manualTurretCommandedSinceSample = false
  internal var turretReferenceLost = false
    private set
  private val turretFeedbackReady get() = turretFeedbackValid && !turretZeroPending && !turretReferenceLost

  private val turretPID = PIDController(
    kP = turretP,
    kD = turretD
  )

  var targetTurretAngle: Angle = 0.0.degrees

  var hiveAlignmentTurretOffset: Angle = 0.0.degrees
  // endregion
  // region Shooter Motor Vars
  // Shooter motor 1 has an encoder.
  val shooterMotor1 = NextMotor(
    "ShooterMotor1",
    anglePerCount = (2 * PI / FLYWHEEL_ENCODER_TICKS_PER_REV).radians
  )

//  private val shooterMotor2 =
//    NextMotor("ShooterMotor2").also {
//      it.direction = NextMotor.Direction.REVERSE
//    }

  private var targetShooterVelocity = 3100.0.rpm

  private val shooterMotorPID = PIDController(
    kP = shooterP,
    kD = shooterD
  )

  var autoAlign = false

  var hivePosition = HivePosition.RedAudience

  lateinit var poseSupplier: () -> Pose?
  lateinit var velocitySupplier: () -> Velocity

  private var turretPIDOn = false
  private var shooterPIDOn = false
  private var movingShotSolutionAvailable = false
  private val movingShotUsesMeasuredRpm get() = shootOnMoveEnabled && projectileReferenceFlywheelRpm > 0.0
  internal var shotTraceObserver: ((rpm: Double?, turretRadians: Double?) -> Unit)? = null
  var nativeTeleop: FastTeleop? = null
  var shooterPidUpdates = 0L
    private set

  private var blockerEngagedPos = BLOCKER_ENGAGED_POSITION
  // endregion

  fun initSystem() {
    stopControl()
    shooterMotorPID.reset()
    turretPID.reset()
    targetShooterVelocity = 3100.0.rpm
  }

  fun stopControl() {
    shotTraceObserver = null
    nativeTeleop = null
    autoAlign = false
    movingShotSolutionAvailable = false
    turretPIDOn = false
    manualTurretCommanded = false
    manualTurretCommandedSinceSample = false
    StopActions.runAll(::stopShooter, { leftTurretServo.power = 0.0 }, { rightTurretServo.power = 0.0 })
  }

  // region Turret
  fun resetTurretAngle() {
    // Disable the PID while resetting.
    turretPIDOn = false
    manualTurretCommanded = false
    manualTurretCommandedSinceSample = false
    turretReferenceLost = false

    leftTurretServo.power = 0.0
    rightTurretServo.power = 0.0

    servoNumRotations = 0
    totalTurretAngle = 0.0.degrees

    prevRawTurretAngle = null

    // Wait for stable encoder readings before establishing zero.
    turretZeroPending = true
    turretZeroCandidate = null
    turretZeroStableSamples = 0
  }

  /**
   * Updates turret position by reading the servo encoder.
   */
  fun updateTurretAngle() {
    val radians = leftTurretServo.angle.baseUnitMagnitude
    val manualTurretTravelPossible = manualTurretCommanded || manualTurretCommandedSinceSample
    manualTurretCommandedSinceSample = false
    turretFeedbackValid = radians.isFinite() && radians in 0.0..TURRET_ENCODER_MAX_RADIANS
    if (!turretFeedbackValid && manualTurretTravelPossible && prevRawTurretAngle != null) {
      turretReferenceLost = true
    }
    if (!turretFeedbackValid || (turretZeroPending && manualTurretTravelPossible)) {
      turretZeroCandidate = null
      turretZeroStableSamples = 0
      return
    }
    if (turretReferenceLost) return
    val rawAngle = radians.coerceAtMost(2 * PI).radians

    // Wait for three consistent readings before establishing zero.
    if (turretZeroPending) {
      val candidate = turretZeroCandidate

      if (candidate != null) {
        val difference = wrapRadians(
          rawAngle.baseUnitMagnitude -
              candidate.baseUnitMagnitude
        )

        if (abs(difference) < Math.toRadians(1.0)) {
          turretZeroStableSamples++
        } else {
          turretZeroStableSamples = 0
        }
      }

      turretZeroCandidate = rawAngle

      if (turretZeroStableSamples >= 2) {
        servoOffsetAngle = -rawAngle
        servoNumRotations = 0
        prevRawTurretAngle = rawAngle
        totalTurretAngle = 0.0.degrees

        turretZeroPending = false

        println("Turret encoder zero established: $rawAngle")
      }

      return
    }

    val previousRaw = prevRawTurretAngle

    // Initialize the encoder if no reference has been established.
    if (previousRaw == null) {
      servoOffsetAngle = -rawAngle
      prevRawTurretAngle = rawAngle
      totalTurretAngle = 0.0.degrees
      return
    }

    val previousRadians = previousRaw.baseUnitMagnitude
    val currentRadians = rawAngle.baseUnitMagnitude

    val delta = currentRadians - previousRadians

    // Only recognize actual transitions across the 0/360 boundary.
    val lowThreshold = PI / 2.0
    val highThreshold = 3.0 * PI / 2.0

    if (
      delta > PI &&
      previousRadians < lowThreshold &&
      currentRadians > highThreshold
    ) {
      // Crossed 0 degrees in the negative direction.
      servoNumRotations -= 1

    } else if (
      delta < -PI &&
      previousRadians > highThreshold &&
      currentRadians < lowThreshold
    ) {
      // Crossed 360 degrees in the positive direction.
      servoNumRotations += 1
    }

    prevRawTurretAngle = rawAngle

    totalTurretAngle =
      (servoNumRotations * 360.0).degrees +
          rawAngle +
          servoOffsetAngle
  }

  fun setTurretAngle(angle: Angle) {
    turretPIDOn = true
    targetTurretAngle = wrapRadians(angle.into(Radians)).radians
  }

  internal fun turretFeedbackAllowsFeed(): Boolean =
    turretFeedbackReady || (!turretPIDOn && !(autoAlign && turretAutoAlign))

  internal fun movingShotAllowsFeed(): Boolean =
    !(autoAlign && turretAutoAlign && shootOnMoveEnabled) || movingShotSolutionAvailable

  fun offsetTurretAlignmentRight() {
    hiveAlignmentTurretOffset += 1.0.degrees
  }

  fun offsetTurretAlignmentLeft() {
    hiveAlignmentTurretOffset -= 1.0.degrees
  }

  // endregion
  // region Shooter
  fun stopShooter() {
    shooterPIDOn = false
    val fast = nativeTeleop
    if (fast != null) fast.shooterTarget(0.0, 0.0, 0.0, 0.0)
    else {
      shooterMotor1.throttle = 0.0
      shooterMotor1.update()
    }
  }

  fun setShooterVelocity(velocity: AngularVelocity) {
    shooterPIDOn = true
    targetShooterVelocity = velocity
  }

  fun changeShooterVelocity(change: AngularVelocity) {
    setShooterVelocity(targetShooterVelocity + change)
  }
  // endregion
  // region Blocker

  fun decrementBlockerEngaged() {
    blockerEngagedPos -= 0.02
  }

  fun incrementBlockerEngaged() {
    blockerEngagedPos += 0.02
  }

  fun engageBlocker() {
    blockerServo.position = blockerEngagedPos
  }

  fun disengageBlocker() {
    blockerServo.position = BLOCKER_RETRACTED_POSITION
  }

  fun toggleHivePosition() {
    hivePosition = when (hivePosition) {
      HivePosition.RedAudience -> HivePosition.RedNonAudience
      HivePosition.RedNonAudience -> HivePosition.RedAudience
      HivePosition.BlueAudience -> HivePosition.BlueNonAudience
      HivePosition.BlueNonAudience -> HivePosition.BlueAudience
    }
  }

  /**
   * Wraps an angle to [-PI, PI].
   */
  private fun wrapRadians(angle: Double): Double {
    return atan2(sin(angle), cos(angle))
  }

  /**
   * Calculates the time needed for a projectile to intercept a stationary
   * target while the shooter is moving.
   *
   * Returns null when no positive, finite interception time exists.
   *
   * All velocities must use compatible units.
   */
  private fun calculateInterceptTime(
    dx: Double,
    dy: Double,
    velocityX: Double,
    velocityY: Double,
    projectileSpeed: Double
  ): Double? {
    val a =
      velocityX * velocityX +
          velocityY * velocityY -
          projectileSpeed * projectileSpeed

    val b = -2.0 * (dx * velocityX + dy * velocityY)
    val c = dx * dx + dy * dy

    if (!a.isFinite() || !b.isFinite() || !c.isFinite()) {
      return null
    }

    // Already at the target.
    if (c <= 1e-12) {
      return 0.0
    }

    // Handle the approximately linear case.
    if (abs(a) < 1e-9) {
      if (abs(b) < 1e-9) {
        return null
      }

      val time = -c / b
      return time.takeIf { it > 0.0 && it.isFinite() }
    }

    val discriminant = b * b - 4.0 * a * c

    if (discriminant < 0.0 || !discriminant.isFinite()) {
      return null
    }

    val sqrtDiscriminant = sqrt(discriminant)
    val denominator = 2.0 * a

    val time1 = (-b - sqrtDiscriminant) / denominator
    val time2 = (-b + sqrtDiscriminant) / denominator

    var bestTime = Double.POSITIVE_INFINITY

    if (time1 > 0.0 && time1.isFinite()) {
      bestTime = time1
    }

    if (time2 > 0.0 && time2.isFinite() && time2 < bestTime) {
      bestTime = time2
    }

    return bestTime.takeIf { it.isFinite() }
  }

  /**
   * Automatically aligns the turret and shooter with the selected HIVE.
   */
  fun autoAlign(currentPosition: Pose) {
    val flywheelVelocity = if (movingShotUsesMeasuredRpm) readFlywheelVelocity() else null
    autoAlign(currentPosition, flywheelVelocity)
  }

  private fun autoAlign(currentPosition: Pose, flywheelVelocity: AngularVelocity?) {
    movingShotSolutionAvailable = false
    val heading = currentPosition.heading()
    val offsetX = turretFBOffsetIn * cos(heading)
    val offsetY = turretFBOffsetIn * sin(heading)

    val dx = hivePosition.pose.x() - (currentPosition.x() + offsetX)
    val dy = hivePosition.pose.y() - (currentPosition.y() + offsetY)
    var aimX = dx
    var aimY = dy

    // region Shoot on the Move
    val projectileSpeed =
      if (shootOnMoveEnabled && ::velocitySupplier.isInitialized) estimateHorizontalProjectileSpeed(flywheelVelocity) else 0.0
    if (projectileSpeed > 0.0 && projectileSpeed.isFinite()) {
      val fieldVelocity = velocitySupplier()

      // Velocity of the turret pivot, including velocity caused by
      // rotation around the robot's center.
      val turretVx = fieldVelocity.vx - fieldVelocity.omega * offsetY
      val turretVy = fieldVelocity.vy + fieldVelocity.omega * offsetX

      val flightTime = calculateInterceptTime(
        dx = dx,
        dy = dy,
        velocityX = turretVx,
        velocityY = turretVy,
        projectileSpeed = projectileSpeed
      )

      // Direct aim helps with spin-up while the feed waits for a valid intercept.
      if (flightTime != null) {
        val predictedAimX = dx - turretVx * flightTime
        val predictedAimY = dy - turretVy * flightTime

        if (predictedAimX.isFinite() && predictedAimY.isFinite()) {
          aimX = predictedAimX
          aimY = predictedAimY
          movingShotSolutionAvailable = true
        }
      }
    }
    // endregion

    if (turretAutoAlign) {
      val relativeAngle = wrapRadians(heading - atan2(aimY, aimX) + hiveAlignmentTurretOffset.into(Radians))
      val currentTurretRadians = totalTurretAngle.baseUnitMagnitude
      turretPIDOn = true
      targetTurretAngle = (currentTurretRadians + wrapRadians(relativeAngle - currentTurretRadians)).radians
    }
    if (shooterAutoAlign) {
      val distanceForShot = hypot(aimX, aimY)
      val shooterVelocity = (
          shooterVelocity1 * distanceForShot.pow(2) +
              shooterVelocity2 * distanceForShot +
              shooterVelocity3
          ).rpm

      setShooterVelocity(shooterVelocity)
    }
  }

  private fun estimateHorizontalProjectileSpeed(flywheelVelocity: AngularVelocity?): Double {
    val referenceSpeed = projectileHorizontalSpeedInPerSec
    val referenceRpm = projectileReferenceFlywheelRpm
    if (referenceSpeed <= 0 || !referenceSpeed.isFinite()) return 0.0
    if (referenceRpm == 0.0) return referenceSpeed
    if (referenceRpm < 0 || !referenceRpm.isFinite() || flywheelVelocity == null) return 0.0
    return referenceSpeed * (flywheelVelocity.into(RotationsPerMinute) / referenceRpm)
  }

  private fun readFlywheelVelocity(): AngularVelocity {
    // A stale native stream must not switch the motor back to SDK reads mid-session.
    return nativeTeleop?.let { it.freshShooterRpm().rpm } ?: shooterMotor1.encoderVelocity
  }

  /**
   * Manually sets turret power.
   * Used for manual teleop turret movements.
   */
  fun setTurretPower(power: Double) {
    turretPIDOn = false
    autoAlign = false
    // Retain powered travel until the next reading, even when the driver releases the trigger.
    manualTurretCommandedSinceSample = manualTurretCommandedSinceSample || manualTurretCommanded
    manualTurretCommanded = power != 0.0
    if (!turretFeedbackValid && manualTurretCommanded && prevRawTurretAngle != null) {
      turretReferenceLost = true
    }
    leftTurretServo.power = power
    rightTurretServo.power = power
  }

  override fun periodic() {
    updateTurretAngle()

    val fast = nativeTeleop
    val aimPose = if (autoAlign && ::poseSupplier.isInitialized) poseSupplier() else null
    val sdkVelocityControl = fast == null && (shooterPIDOn || (aimPose != null && shooterAutoAlign))
    val needsMovingShotRpm = aimPose != null && movingShotUsesMeasuredRpm
    val motorVelocity = if (sdkVelocityControl || needsMovingShotRpm) readFlywheelVelocity() else null
    if (aimPose != null) autoAlign(aimPose, motorVelocity)
    else movingShotSolutionAvailable = false

    // region Turret PID
    if (turretPIDOn) manualTurretCommanded = false
    if (turretPIDOn && !turretFeedbackReady) {
      turretPID.reset()
      StopActions.runAll({ leftTurretServo.power = 0.0 }, { rightTurretServo.power = 0.0 })
    } else if (turretPIDOn) {
      turretPID.coefficients.kP = turretP
      turretPID.coefficients.kD = turretD

      val turretError = (targetTurretAngle - totalTurretAngle).baseUnitMagnitude

      // Static friction compensation.
      val turretFF = if (abs(turretError) > 0.01) {
        turretkS * sign(turretError)
      } else {
        0.0
      }

      val turretPower = (turretPID.calculate(error = turretError) + turretFF).coerceIn(-1.0, 1.0)

      leftTurretServo.power = turretPower
      rightTurretServo.power = turretPower
    }
    // endregion
    // region Shooter Motor PID
    if (shooterPIDOn && fast != null) {
      fast.shooterTarget(targetShooterVelocity.baseUnitMagnitude, shooterP, shooterD, shooterkV)
    } else if (shooterPIDOn && motorVelocity != null && motorVelocity.baseUnitMagnitude.isFinite()) {
      shooterMotorPID.coefficients.kP = shooterP
      shooterMotorPID.coefficients.kD = shooterD

      // Only velocity feedforward is configured for this motor.
      val motorFF = shooterkV * targetShooterVelocity.baseUnitMagnitude
      val velocityError = (targetShooterVelocity - motorVelocity).baseUnitMagnitude

      val shooterPower = (shooterMotorPID.calculate(error = velocityError) + motorFF).coerceIn(-1.0, 1.0)

      shooterMotor1.throttle = shooterPower
      shooterPidUpdates++
//      shooterMotor2.throttle = shooterPower
    } else if (shooterPIDOn) {
      shooterMotorPID.reset()
      shooterMotor1.throttle = 0.0
    }
    // endregion
    shotTraceObserver?.invoke(
      motorVelocity?.into(RotationsPerMinute) ?: fast?.freshShooterRpm(),
      totalTurretAngle.baseUnitMagnitude.takeIf { turretFeedbackReady },
    )
  }
}
