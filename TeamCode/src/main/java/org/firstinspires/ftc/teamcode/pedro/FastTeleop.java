package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxController;
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch;
import com.qualcomm.hardware.lynx.LynxModuleIntf;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import dev.anygeneric.blazeftc.AcceleratedMotor;
import dev.anygeneric.blazeftc.BlazeFTC;
import org.ftcbiobuzz.pedro.BlazeControl;

import java.lang.reflect.Field;
import java.util.Locale;

/** One Teleop instance owns polling, pose updates and setpoint publication. */
public final class FastTeleop implements AutoCloseable {
    final double[] snapshot = new double[10];
    private final double[] timing = new double[12];
    private final FastPinpointLocalizer localizer;
    private boolean ready;
    private boolean nativeShooter;
    private boolean shooterFeedbackFresh;

    FastTeleop(FastPinpointLocalizer localizer) {
        this.localizer = localizer;
    }

    public static FastTeleop prepare(HardwareMap hardware, Follower follower, int depth, boolean refill) {
        FastPinpointLocalizer localizer = (FastPinpointLocalizer) follower.localizer;
        GoBildaPinpointDriver pinpoint = hardware.get(GoBildaPinpointDriver.class,
                PedroConstants.localizerConfig.name.get());
        DcMotorEx motor = hardware.get(DcMotorEx.class, "ShooterMotor1");
        boolean nativeShooterMode = motor.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        AcceleratedMotor shooter = new AcceleratedMotor(motor);
        if (!(pinpoint.getDeviceClient() instanceof LynxI2cDeviceSynch)) {
            throw new IllegalStateException("Native Pinpoint requires a Lynx I2C device");
        }
        LynxI2cDeviceSynch client = (LynxI2cDeviceSynch) pinpoint.getDeviceClient();
        try {
            // These are the same SDK fields used by Blaze's Pinpoint adapter.
            Field bus = LynxI2cDeviceSynch.class.getDeclaredField("bus");
            Field module = LynxController.class.getDeclaredField("module");
            bus.setAccessible(true);
            module.setAccessible(true);
            int address = ((LynxModuleIntf) module.get(client)).getModuleAddress();
            BlazeFTC.load();
            if (BlazeFTC.VERSION_LOADED != 1 || !BlazeControl.prepareFastTeleop(address, bus.getInt(client),
                    nativeShooterMode ? shooter.getHubId() : -1, shooter.getPortNumber(),
                    shooter.getOperationalDirection0() == DcMotorSimple.Direction.REVERSE,
                    depth, refill)) {
                throw new IllegalStateException("Could not prepare the native Teleop session");
            }
        } catch (ReflectiveOperationException error) {
            throw new IllegalStateException("Could not resolve the Pinpoint I2C bus", error);
        }
        return new FastTeleop(localizer);
    }

    public boolean activate() {
        int flags = BlazeControl.readFastTeleop(snapshot);
        if ((flags & 1) == 0) return false;
        localizer.attach(this);
        applySnapshot(flags);
        return true;
    }

    public void refresh() {
        applySnapshot(BlazeControl.readFastTeleop(snapshot));
    }

    void applySnapshot(int flags) {
        ready = (flags & 2) != 0;
        nativeShooter = (flags & 4) != 0;
        shooterFeedbackFresh = nativeShooter && (flags & 8) != 0;
        localizer.update();
    }

    public boolean poseIsFresh() { return ready; }
    public boolean hasNativeShooter() { return nativeShooter; }
    public long poseSamples() { return (long) snapshot[6]; }
    public long shooterSamples() { return (long) snapshot[7]; }
    public double shooterRpm() { return snapshot[8] * (60 / (2 * Math.PI)); }
    public double freshShooterRpm() { return shooterFeedbackFresh ? shooterRpm() : Double.NaN; }
    public double shooterPower() { return snapshot[9]; }

    public void shooterTarget(double radiansPerSecond, double p, double d, double kv) {
        if (!BlazeControl.setShooter(radiansPerSecond, p, d, kv)) {
            throw new IllegalStateException("Native shooter session is unavailable");
        }
    }

    public void reportTiming(long run, String profile, double driveHz, double gamepadHz, double poseHz, double shooterHz,
                             long drivePeakNs, long submitPeakNs) {
        BlazeControl.readFastTiming(timing);
        RobotLog.ii("BioBuzzBlazeTiming", String.format(Locale.ROOT,
                "event=sample run=%d profile=%s pose_backend=native pose_fresh=%s shooter_backend=%s drive_hz=%.1f gamepad_hz=%.1f pinpoint_hz=%.1f shooter_hz=%.1f "
                        + "drive_peak_us=%d submit_peak_us=%d pose_age_us=%.0f "
                        + "pin_timeout=%.0f pin_rejected=%.0f pin_retry=%.0f "
                        + "bulk_timeout=%.0f bulk_ignored=%.0f reads_dispatched=%.0f reads_dropped=%.0f "
                        + "read_queue_peak_us=%.0f bulk_reply_peak_us=%.0f scheduler_peak_us=%.0f bulk_control_peak_us=%.0f",
                run, profile, ready ? "yes" : "no", nativeShooter ? "native" : "sdk", driveHz, gamepadHz, poseHz, shooterHz,
                drivePeakNs / 1_000, submitPeakNs / 1_000,
                timing[0], timing[1], timing[2], timing[3], timing[4], timing[5], timing[6],
                timing[7], timing[8], timing[9], timing[10], timing[11]));
    }

    @Override
    public void close() {
        ready = false;
        shooterFeedbackFresh = false;
        BlazeControl.stopFastTeleop();
    }
}
