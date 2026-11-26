package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.anygeneric.blazeftc.AcceleratedMotor;
import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc.BlazeFTC;

/** Uses the same Pedro wheel math and hardware configuration with Blaze drive writes while active. */
final class BlazeMecanum extends TimedMecanum {
    private final HardwareMap hardwareMap;
    private final AcceleratedMotor[] motors;
    private final double[] sent = new double[4];
    private boolean active;

    BlazeMecanum(HardwareMap hardwareMap, MecanumConfig config, ParkTiming timing) {
        super(hardwareMap, config, timing);
        this.hardwareMap = hardwareMap;
        String[] names = {config.frontLeftName.get(), config.frontRightName.get(),
                config.backLeftName.get(), config.backRightName.get()};
        motors = new AcceleratedMotor[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i] = new AcceleratedMotor(hardwareMap.get(DcMotorEx.class, names[i]));
        }
    }

    void startBlaze() {
        if (active) return;
        BlazeFTC.load();
        if (BlazeFTC.VERSION_LOADED != 1) {
            throw new LinkageError("Expected the FTCBioBuzz Blaze quickstart library");
        }
        BlazeDummyPlug.initializeBlazeFTC(hardwareMap);
        BlazeFTC.run(0);
        active = true;
    }

    void endBlaze() {
        if (!active) return;
        try {
            zeroBlaze();
        } finally {
            active = false;
            BlazeDummyPlug.closeBlazeFTC();
        }
    }

    @Override
    public void applyDrive(DrivePowers power) {
        if (!active) {
            super.applyDrive(power);
            return;
        }
        double[] wheels = computeWheelPowersUnnormalized(power);
        double divisor = 1;
        for (double wheel : wheels) divisor = Math.max(divisor, Math.abs(wheel));
        if (!Double.isFinite(divisor)) {
            zeroBlaze();
            return;
        }
        for (int i = 0; i < wheels.length; i++) {
            double desired = wheels[i] / divisor;
            wheelPowers[i] = desired;
            if (Math.abs(sent[i] - desired) >= config.powerThreshold.get()
                    || Math.signum(sent[i]) != Math.signum(desired)) {
                write(i, desired);
            }
        }
    }

    @Override
    public void stop(boolean brake) {
        if (active) zeroBlaze();
        super.stop(brake);
    }

    private void zeroBlaze() {
        for (int i = 0; i < motors.length; i++) {
            wheelPowers[i] = 0;
            write(i, 0);
        }
    }

    private void write(int index, double power) {
        AcceleratedMotor motor = motors[index];
        double physical = motor.getOperationalDirection0() == DcMotorSimple.Direction.REVERSE
                ? -power : power;
        BlazeFTC.setMotorPower(motor.getHubId(), motor.getPortNumber(), physical);
        sent[index] = power;
    }
}
