package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;

/** Rejects SDK reads that may contain cached or incomplete Pinpoint measurements. */
class CheckedPinpointLocalizer extends PinpointLocalizer {
    private static final long BAD_READ_TIMEOUT_NS = 100_000_000L;
    // The Pinpoint holds its outputs for about 250 ms during normal IMU calibration.
    private static final long READY_TIMEOUT_NS = 500_000_000L;
    private final GoBildaPinpointDriver device;
    private final ParkTiming timing;
    private MotionState accepted;
    private boolean usable;
    private long rejectedSince;

    CheckedPinpointLocalizer(HardwareMap hardware, PinpointConfig config, ParkTiming timing) {
        super(hardware, config);
        device = hardware.get(GoBildaPinpointDriver.class, config.name.get());
        this.timing = timing;
        checkSample();
    }

    @Override
    public void update() {
        // Pedro calls update() from its constructor before this class has its device reference.
        if (device == null) {
            super.update();
            return;
        }
        boolean timed = timing != null && timing.active();
        long start = timed ? System.nanoTime() : 0L;
        try {
            super.update();
            checkSample();
        } finally {
            if (timed) timing.pinpoint(System.nanoTime() - start);
        }
    }

    private void checkSample() {
        MotionState sample = super.state();
        DeviceStatus status = device.getDeviceStatus();
        if (status == DeviceStatus.READY && finite(sample)) {
            accepted = sample;
            usable = true;
            return;
        }

        long now = System.nanoTime();
        if (usable || accepted == null) {
            rejectedSince = now;
            Pose retained = accepted == null ? Pose.zero() : accepted.pose();
            accepted = MotionState.ofVelocity(retained, Velocity.zero());
        }
        usable = false;
        boolean waitingForReady = status == DeviceStatus.CALIBRATING || status == DeviceStatus.NOT_READY;
        long timeout = waitingForReady ? READY_TIMEOUT_NS : BAD_READ_TIMEOUT_NS;
        if (now - rejectedSince >= timeout) {
            String reason = status == DeviceStatus.READY ? "non-finite pose or velocity" : String.valueOf(status);
            throw new IllegalStateException("Pinpoint unavailable for " + timeout / 1_000_000 + " ms: " + reason);
        }
    }

    @Override
    public MotionState state() {
        return accepted == null ? super.state() : accepted;
    }

    @Override
    public void setPose(Pose pose) {
        super.setPose(pose);
        if (accepted != null) accepted = accepted.withPose(pose);
    }

    boolean poseUsable() {
        return usable;
    }

    private static boolean finite(MotionState sample) {
        Pose pose = sample.pose();
        Velocity velocity = sample.velocity();
        return Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading())
                && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy) && Double.isFinite(velocity.omega);
    }
}
