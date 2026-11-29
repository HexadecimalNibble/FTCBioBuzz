package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Uses the SDK for setup, then consumes coherent native snapshots in Teleop. */
final class FastPinpointLocalizer extends CheckedPinpointLocalizer {
    private FastTeleop session;
    private MotionState current;
    private Pose raw;
    private Pose rawAnchor;
    private Pose fieldAnchor;
    private long sequence;
    private boolean hasFreshVelocity;

    FastPinpointLocalizer(HardwareMap hardware, PinpointConfig config) {
        super(hardware, config, null);
    }

    void attach(FastTeleop session) {
        current = super.state();
        this.session = session;
        hasFreshVelocity = true;
    }

    @Override
    public void update() {
        if (session == null) {
            super.update();
            return;
        }
        if (!session.poseIsFresh()) {
            if (hasFreshVelocity) {
                current = MotionState.ofVelocity(current.pose(), Velocity.zero());
                hasFreshVelocity = false;
            }
            return;
        }
        if (sequence == session.poseSamples()) return;
        sequence = session.poseSamples();
        double[] sample = session.snapshot;
        raw = new Pose(sample[0], sample[1], sample[2]);
        if (fieldAnchor != null && rawAnchor == null) rawAnchor = raw;
        double rotation = fieldAnchor == null ? 0 : fieldAnchor.heading() - rawAnchor.heading();
        Pose pose = raw;
        if (fieldAnchor != null) {
            Vector2D offset = raw.toVector2D().minus(rawAnchor.toVector2D()).rotate(rotation);
            pose = new Pose(fieldAnchor.x() + offset.x(), fieldAnchor.y() + offset.y(),
                    raw.heading() + rotation);
        }
        Vector2D velocity = Vector2D.cartesian(sample[3], sample[4]).rotate(rotation);
        current = MotionState.ofVelocity(pose, new Velocity(velocity.x(), velocity.y(), sample[5]));
        hasFreshVelocity = true;
    }

    @Override
    public MotionState state() {
        return session == null ? super.state() : current;
    }

    @Override
    boolean poseUsable() {
        return session == null ? super.poseUsable() : session.poseIsFresh();
    }

    @Override
    public void setPose(Pose pose) {
        if (session == null) {
            super.setPose(pose);
            return;
        }
        rawAnchor = session.poseIsFresh() ? raw : null;
        fieldAnchor = pose;
        current = MotionState.ofVelocity(pose, Velocity.zero());
        hasFreshVelocity = false;
    }

    @Override
    public void reset() {
        if (session == null) super.reset();
        else setPose(Pose.zero());
    }
}
