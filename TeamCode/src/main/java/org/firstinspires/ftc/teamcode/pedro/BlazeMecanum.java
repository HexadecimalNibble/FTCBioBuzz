package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;
import org.firstinspires.ftc.teamcode.StopActions;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.anygeneric.blazeftc.AcceleratedMotor;
import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc.BlazeFTC;
import org.ftcbiobuzz.pedro.BlazeControl;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

/** Uses the same Pedro wheel math and hardware configuration with Blaze drive writes while active. */
final class BlazeMecanum extends TimedMecanum {
    private final HardwareMap hardwareMap;
    private final AcceleratedMotor[] motors;
    private final Runnable[] zeroWrites;
    private final double[] sent = new double[4];
    private final DriveBatch[] batches;
    private final DriveBatch[] batchByWheel = new DriveBatch[4];

    private static final class DriveBatch {
        final int address;
        final double[] powers = new double[4];
        final boolean[] assigned = new boolean[4];
        boolean dirty;

        DriveBatch(int address) { this.address = address; }

        void reset() {
            Arrays.fill(powers, Double.NaN);
            dirty = false;
        }

        void set(int port, double power) {
            powers[port] = power;
            dirty = true;
        }

        boolean submit() {
            return !dirty || BlazeControl.writeDrive(address, powers[0], powers[1], powers[2], powers[3]);
        }
    }
    private boolean active;

    BlazeMecanum(HardwareMap hardwareMap, MecanumConfig config, ParkTiming timing,
                 CheckedPinpointLocalizer localizer) {
        super(hardwareMap, config, timing, localizer);
        this.hardwareMap = hardwareMap;
        String[] names = {config.frontLeftName.get(), config.frontRightName.get(),
                config.backLeftName.get(), config.backRightName.get()};
        motors = new AcceleratedMotor[names.length];
        zeroWrites = new Runnable[names.length];
        Map<Integer, DriveBatch> byAddress = new LinkedHashMap<>();
        for (int i = 0; i < names.length; i++) {
            int wheel = i;
            zeroWrites[i] = () -> write(wheel, 0);
            AcceleratedMotor motor = new AcceleratedMotor(hardwareMap.get(DcMotorEx.class, names[i]));
            motors[i] = motor;
            DriveBatch batch = byAddress.computeIfAbsent(motor.getHubId(), DriveBatch::new);
            int port = motor.getPortNumber();
            if (port < 0 || port >= batch.powers.length || batch.assigned[port]) {
                throw new IllegalArgumentException("Invalid or duplicate drive port for " + names[i]);
            }
            batch.assigned[port] = true;
            batchByWheel[i] = batch;
        }
        batches = byAddress.values().toArray(new DriveBatch[0]);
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
        try {
            for (DriveBatch batch : batches) {
                if (!BlazeControl.hasModule(batch.address)) {
                    throw new IllegalStateException("Blaze drive hub is missing: " + batch.address);
                }
            }
        } catch (RuntimeException | LinkageError error) {
            endBlaze();
            throw error;
        }
    }

    void endBlaze() {
        if (!active) return;
        StopActions.runAll(this::zeroBlaze, () -> {
            active = false;
            BlazeDummyPlug.closeBlazeFTC();
        });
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
        double threshold = config.powerThreshold.get();
        for (DriveBatch batch : batches) batch.reset();
        for (int i = 0; i < wheels.length; i++) {
            double desired = wheels[i] / divisor;
            wheelPowers[i] = desired;
            if (Math.abs(sent[i] - desired) >= threshold
                    || Math.signum(sent[i]) != Math.signum(desired)) {
                AcceleratedMotor motor = motors[i];
                batchByWheel[i].set(motor.getPortNumber(), physicalPower(motor, desired));
            }
        }
        for (DriveBatch batch : batches) {
            if (!batch.submit()) {
                zeroBlaze();
                throw new IllegalStateException("Could not enqueue drive powers for hub " + batch.address);
            }
        }
        for (int i = 0; i < wheels.length; i++) {
            if (!Double.isNaN(batchByWheel[i].powers[motors[i].getPortNumber()])) {
                sent[i] = wheelPowers[i];
            }
        }
    }

    @Override
    public void stop(boolean brake) {
        if (active) StopActions.runAll(this::zeroBlaze, () -> super.stop(brake));
        else super.stop(brake);
    }

    private void zeroBlaze() {
        Arrays.fill(wheelPowers, 0);
        StopActions.runAll(zeroWrites);
    }

    private void write(int index, double power) {
        AcceleratedMotor motor = motors[index];
        BlazeFTC.setMotorPower(motor.getHubId(), motor.getPortNumber(), physicalPower(motor, power));
        sent[index] = power;
    }

    private static double physicalPower(AcceleratedMotor motor, double power) {
        return motor.getOperationalDirection0() == DcMotorSimple.Direction.REVERSE ? -power : power;
    }
}
