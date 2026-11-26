package org.firstinspires.ftc.teamcode.pathing;

/** Build one profile during INIT using gains and physical coefficients measured on the robot. */
public final class ForesightTuning {
    public static final class Gains {
        public double proportional, integral, derivative, targetFeedforward, staticTargetFeedforward;

        public Gains(double proportional, double targetFeedforward) {
            this.proportional = proportional;
            this.targetFeedforward = targetFeedforward;
        }

        private void write(double[] output, int offset) {
            output[offset] = proportional;
            output[offset + 1] = integral;
            output[offset + 2] = derivative;
            output[offset + 3] = targetFeedforward;
            output[offset + 4] = staticTargetFeedforward;
        }
    }

    public final Gains heading = new Gains(1.0, 0);
    public final Gains forward = new Gains(0.08, 0);
    public final Gains strafe = new Gains(0.08, 0);
    public final Gains brake = new Gains(0, 0.025);
    public final Gains coast = new Gains(0, 0.025);
    public double maximumForwardSpeed = 40;
    public double maximumStrafeSpeed = 30;
    public double naturalForwardDeceleration = 25;
    public double naturalStrafeDeceleration = 35;
    public double staticHeadingFeedforward;
    /** Row-major forward/strafe brake coefficient matrices. */
    public final double[] linearBrake = {0, 0, 0, 0};
    public final double[] quadraticBrake = {0.02, 0, 0, 0.02};
    public double linearHeadingBrake;
    public double quadraticHeadingBrake;

    double[] encode() {
        double[] output = new double[40];
        heading.write(output, 0);
        forward.write(output, 5);
        strafe.write(output, 10);
        brake.write(output, 15);
        coast.write(output, 20);
        output[25] = maximumForwardSpeed;
        output[26] = maximumStrafeSpeed;
        output[27] = naturalForwardDeceleration;
        output[28] = naturalStrafeDeceleration;
        output[29] = staticHeadingFeedforward;
        System.arraycopy(linearBrake, 0, output, 30, 4);
        output[34] = linearHeadingBrake;
        System.arraycopy(quadraticBrake, 0, output, 35, 4);
        output[39] = quadraticHeadingBrake;
        return output;
    }
}
