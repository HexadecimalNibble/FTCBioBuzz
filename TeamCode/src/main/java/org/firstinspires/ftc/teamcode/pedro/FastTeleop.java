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
import dev.anygeneric.blazeftc.AcceleratedMotor;
import dev.anygeneric.blazeftc.BlazeFTC;
import org.ftcbiobuzz.pedro.BlazeControl;

import java.lang.reflect.Field;

/** One Teleop instance owns polling, pose updates and setpoint publication. */
public final class FastTeleop implements AutoCloseable {
    final double[] snapshot = new double[10];
    private final FastPinpointLocalizer localizer;
    private boolean ready;
    private boolean nativeShooter;

    private FastTeleop(FastPinpointLocalizer localizer) {
        this.localizer = localizer;
    }

    public static FastTeleop prepare(HardwareMap hardware, Follower follower) {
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
                    shooter.getOperationalDirection0() == DcMotorSimple.Direction.REVERSE)) {
                throw new IllegalStateException("Could not prepare the native Teleop session");
            }
        } catch (ReflectiveOperationException error) {
            throw new IllegalStateException("Could not resolve the Pinpoint I2C bus", error);
        }
        FastTeleop session = new FastTeleop(localizer);
        localizer.attach(session);
        return session;
    }

    public void refresh() {
        int flags = BlazeControl.readFastTeleop(snapshot);
        if ((flags & 1) == 0) throw new IllegalStateException("Native Teleop session did not start");
        ready = (flags & 2) != 0;
        nativeShooter = (flags & 4) != 0;
        localizer.update();
    }

    public boolean poseIsFresh() { return ready; }
    public boolean hasNativeShooter() { return nativeShooter; }
    public long poseSamples() { return (long) snapshot[6]; }
    public long shooterSamples() { return (long) snapshot[7]; }
    public double shooterRpm() { return snapshot[8] * (60 / (2 * Math.PI)); }
    public double shooterPower() { return snapshot[9]; }

    public void shooterTarget(double radiansPerSecond, double p, double d, double kv) {
        if (!BlazeControl.setShooter(radiansPerSecond, p, d, kv)) {
            throw new IllegalStateException("Native shooter session is unavailable");
        }
    }

    @Override
    public void close() {
        ready = false;
        BlazeControl.stopFastTeleop();
    }
}
