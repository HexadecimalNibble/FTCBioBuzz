package org.firstinspires.ftc.teamcode.sim;

import org.codeblooded.ftcodesim.hardware.devices.SimPinpoint;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedDrivetrain;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** A pose write calibrates the sensor's field frame. Only Auto setup places the chassis. */
final class BiobuzzSimPinpoint extends SimPinpoint {
    private boolean placeDuringAutoInit;
    private double offsetX;
    private double offsetY;
    private double headingOffset;

    BiobuzzSimPinpoint(SimulatedDrivetrain drivetrain) {
        super(drivetrain);
    }

    void allowAutoPlacement(boolean allow) {
        placeDuringAutoInit = allow;
    }

    @Override public void setPosition(Pose2D requested) {
        if (placeDuringAutoInit) {
            offsetX = offsetY = headingOffset = 0.0;
            super.setPosition(requested);
            return;
        }
        update();
        Pose2D ground = super.getPosition();
        headingOffset = requested.getHeading(AngleUnit.RADIANS) - ground.getHeading(AngleUnit.RADIANS);
        double x = ground.getX(DistanceUnit.INCH);
        double y = ground.getY(DistanceUnit.INCH);
        offsetX = requested.getX(DistanceUnit.INCH) - rotateX(x, y);
        offsetY = requested.getY(DistanceUnit.INCH) - rotateY(x, y);
    }

    @Override public Pose2D getPosition() {
        Pose2D ground = super.getPosition();
        double x = ground.getX(DistanceUnit.INCH);
        double y = ground.getY(DistanceUnit.INCH);
        return new Pose2D(DistanceUnit.INCH, rotateX(x, y) + offsetX, rotateY(x, y) + offsetY,
                AngleUnit.RADIANS, ground.getHeading(AngleUnit.RADIANS) + headingOffset);
    }

    @Override public double getPosX(DistanceUnit unit) { return getPosition().getX(unit); }
    @Override public double getPosY(DistanceUnit unit) { return getPosition().getY(unit); }
    @Override public double getHeading(AngleUnit unit) { return getPosition().getHeading(unit); }

    @Override public double getHeading(UnnormalizedAngleUnit unit) {
        return unit.fromRadians(super.getHeading(UnnormalizedAngleUnit.RADIANS) + headingOffset);
    }

    @Override public double getVelX(DistanceUnit unit) {
        return rotateX(super.getVelX(unit), super.getVelY(unit));
    }

    @Override public double getVelY(DistanceUnit unit) {
        return rotateY(super.getVelX(unit), super.getVelY(unit));
    }

    private double rotateX(double x, double y) {
        return Math.cos(headingOffset) * x - Math.sin(headingOffset) * y;
    }

    private double rotateY(double x, double y) {
        return Math.sin(headingOffset) * x + Math.cos(headingOffset) * y;
    }
}
