package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.math.Vector2D;
import org.codeblooded.ftcodesim.hardware.devices.SimPinpoint;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedDrivetrain;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.function.LongSupplier;

/** Models ideal Pinpoint odometry using the robot's pod geometry and the SDK settings. */
final class BiobuzzSimPinpoint extends SimPinpoint {
    // Physical values are fixed independently of PedroConstants.localizerConfig.
    private static final double FORWARD_POD_LEFT = 2.703127523106853;
    private static final double STRAFE_POD_FORWARD = 0.5665956707451287;
    private static final double FOUR_BAR_TICKS_PER_MM = 19.89436789f;
    private static final double SWINGARM_TICKS_PER_MM = 13.26291192f;
    private static final long IMU_CALIBRATION_NANOS = 250_000_000L;

    private final LongSupplier nanoTime;
    private boolean placeDuringAutoInit;
    int imuCalibrationCount;
    private double offsetX;
    private double offsetY;
    private double headingOffset;
    private double configuredPodLeft = FORWARD_POD_LEFT;
    private double configuredPodForward = STRAFE_POD_FORWARD;
    private double resolutionScale = 1.0;
    private int forwardSign = 1;
    private int strafeSign = 1;
    private Pose2D previousGround;
    private double previousHeading;
    private double errorX;
    private double errorY;
    private boolean failReads;
    private boolean rejectReads;
    private DeviceStatus deviceStatus = DeviceStatus.READY;
    private Long calibrationStarted;

    BiobuzzSimPinpoint(SimulatedDrivetrain drivetrain, LongSupplier nanoTime) {
        super(drivetrain);
        this.nanoTime = nanoTime;
    }

    void allowAutoPlacement(boolean allow) {
        placeDuringAutoInit = allow;
    }

    void failReads() {
        failReads = true;
    }

    void rejectReads(boolean reject) {
        rejectReads = reject;
    }

    @Override public DeviceStatus getDeviceStatus() {
        return deviceStatus;
    }

    @Override public void setOffsets(double xOffset, double yOffset, DistanceUnit unit) {
        configuredPodLeft = DistanceUnit.INCH.fromUnit(unit, xOffset);
        configuredPodForward = DistanceUnit.INCH.fromUnit(unit, yOffset);
    }

    @Override public void setEncoderDirections(EncoderDirection xDirection, EncoderDirection yDirection) {
        forwardSign = xDirection == EncoderDirection.REVERSED ? 1 : -1;
        strafeSign = yDirection == EncoderDirection.FORWARD ? 1 : -1;
    }

    @Override public void setEncoderResolution(GoBildaOdometryPods pod) {
        setEncoderResolution(pod == GoBildaOdometryPods.goBILDA_4_BAR_POD
                ? FOUR_BAR_TICKS_PER_MM : SWINGARM_TICKS_PER_MM, DistanceUnit.MM);
    }

    @Override public void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) {
        resolutionScale = FOUR_BAR_TICKS_PER_MM * unit.toMm(1.0) / ticksPerUnit;
    }

    @Override public void update() {
        if (failReads) throw new IllegalStateException("Simulated Pinpoint read failure");
        if (rejectReads) {
            deviceStatus = DeviceStatus.FAULT_BAD_READ;
            return;
        }
        if (calibrationStarted != null && nanoTime.getAsLong() - calibrationStarted < IMU_CALIBRATION_NANOS) {
            deviceStatus = DeviceStatus.CALIBRATING;
            return;
        }
        sampleMotion();
        calibrationStarted = null;
        deviceStatus = DeviceStatus.READY;
    }

    private void sampleMotion() {
        super.update();
        Pose2D ground = super.getPosition();
        double heading = super.getHeading(UnnormalizedAngleUnit.RADIANS);
        if (previousGround != null) {
            double dx = ground.getX(DistanceUnit.INCH) - previousGround.getX(DistanceUnit.INCH);
            double dy = ground.getY(DistanceUnit.INCH) - previousGround.getY(DistanceUnit.INCH);
            double turn = heading - previousHeading;
            Vector2D error = fieldError(dx, dy, turn, previousHeading + turn / 2);
            errorX += error.x();
            errorY += error.y();
        }
        previousGround = ground;
        previousHeading = heading;
    }

    @Override public void setPosition(Pose2D requested) {
        if (placeDuringAutoInit) {
            super.setPosition(requested);
            // Placement changes the world rather than rolling the odometry wheels.
            previousGround = null;
        }
        rebase(requested);
    }

    @Override public void resetPosAndIMU() {
        rebase(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0));
        recalibrateIMU();
    }

    @Override public void recalibrateIMU() {
        imuCalibrationCount++;
        calibrationStarted = nanoTime.getAsLong();
    }

    private void rebase(Pose2D requested) {
        sampleMotion();
        Pose2D ground = super.getPosition();
        headingOffset = requested.getHeading(AngleUnit.RADIANS) - previousHeading;
        double x = ground.getX(DistanceUnit.INCH);
        double y = ground.getY(DistanceUnit.INCH);
        offsetX = requested.getX(DistanceUnit.INCH) - rotateX(x, y, headingOffset);
        offsetY = requested.getY(DistanceUnit.INCH) - rotateY(x, y, headingOffset);
        errorX = errorY = 0.0;
    }

    @Override public Pose2D getPosition() {
        Pose2D ground = super.getPosition();
        double x = ground.getX(DistanceUnit.INCH);
        double y = ground.getY(DistanceUnit.INCH);
        return new Pose2D(DistanceUnit.INCH,
                rotateX(x, y, headingOffset) + offsetX + errorX,
                rotateY(x, y, headingOffset) + offsetY + errorY,
                AngleUnit.RADIANS, previousHeading + headingOffset);
    }

    @Override public double getPosX(DistanceUnit unit) { return getPosition().getX(unit); }
    @Override public double getPosY(DistanceUnit unit) { return getPosition().getY(unit); }
    @Override public double getHeading(AngleUnit unit) { return getPosition().getHeading(unit); }

    @Override public double getHeading(UnnormalizedAngleUnit unit) {
        return unit.fromRadians(previousHeading + headingOffset);
    }

    @Override public double getVelX(DistanceUnit unit) {
        return unit.fromInches(measuredVelocity().x());
    }

    @Override public double getVelY(DistanceUnit unit) {
        return unit.fromInches(measuredVelocity().y());
    }

    private Vector2D measuredVelocity() {
        double x = super.getVelX(DistanceUnit.INCH);
        double y = super.getVelY(DistanceUnit.INCH);
        double turn = super.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        Vector2D error = fieldError(x, y, turn, previousHeading);
        return Vector2D.cartesian(rotateX(x, y, headingOffset) + error.x(),
                rotateY(x, y, headingOffset) + error.y());
    }

    private Vector2D fieldError(double fieldX, double fieldY, double turn, double heading) {
        double bodyX = rotateX(fieldX, fieldY, -heading);
        double bodyY = rotateY(fieldX, fieldY, -heading);
        // A turn rolls each pod by its signed distance from the center. Pinpoint subtracts
        // that contribution using the configured offsets after decoding the pod movement.
        double measuredX = (bodyX - FORWARD_POD_LEFT * turn) * forwardSign * resolutionScale
                + configuredPodLeft * turn;
        double measuredY = (bodyY + STRAFE_POD_FORWARD * turn) * strafeSign * resolutionScale
                - configuredPodForward * turn;
        double fieldHeading = heading + headingOffset;
        return Vector2D.cartesian(rotateX(measuredX - bodyX, measuredY - bodyY, fieldHeading),
                rotateY(measuredX - bodyX, measuredY - bodyY, fieldHeading));
    }

    private static double rotateX(double x, double y, double angle) {
        return Math.cos(angle) * x - Math.sin(angle) * y;
    }

    private static double rotateY(double x, double y, double angle) {
        return Math.sin(angle) * x + Math.cos(angle) * y;
    }
}
