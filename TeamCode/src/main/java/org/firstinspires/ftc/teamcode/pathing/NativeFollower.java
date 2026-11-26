package org.firstinspires.ftc.teamcode.pathing;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** One Rust follower session. Angles are radians, distances are inches. */
public final class NativeFollower implements AutoCloseable {
    public static final int STOP = 0;
    public static final int KEEP = 1;
    public static final int DRIVE = 2;
    public static final int FOLLOW = 1;

    static {
        System.loadLibrary("pedro_android");
        if (nativeVersion() != 2) throw new LinkageError("Unexpected Pedro JNI version");
    }

    private static final int OUTPUT = 6 * Double.BYTES;
    private final ByteBuffer io = ByteBuffer.allocateDirect(17 * Double.BYTES)
            .order(ByteOrder.LITTLE_ENDIAN);
    private long handle;

    public NativeFollower(double powerLimit) {
        this(powerLimit, new ForesightTuning());
    }

    public NativeFollower(double powerLimit, ForesightTuning tuning) {
        handle = nativeCreate(powerLimit, tuning.encode());
        if (handle == 0) throw new IllegalArgumentException("Invalid follower tuning or power limit");
    }

    public synchronized void follow(PathBuilder path) {
        check(nativeFollow(requireHandle(), path.encode()));
    }

    public synchronized void stop() {
        check(nativeCommand(requireHandle(), 0, 0, 0, 0, 0));
    }

    public synchronized void hold(double x, double y, double heading, boolean scaled) {
        check(nativeCommand(requireHandle(), 1, x, y, heading, scaled ? 1 : 0));
    }

    public synchronized void manual(double forward, double left, double turn) {
        check(nativeCommand(requireHandle(), 2, forward, left, turn, 0));
    }

    /** Writes the result into a reusable loop-owned output object. */
    public synchronized void tick(double x, double y, double heading, double vx, double vy,
                                  double omega, Output output) {
        io.putDouble(0, x).putDouble(8, y).putDouble(16, heading);
        io.putDouble(24, vx).putDouble(32, vy).putDouble(40, omega);
        output.action = nativeTick(requireHandle(), io);
        check(output.action);
        for (int i = 0; i < 4; i++) output.wheels[i] = result(i);
        output.mode = (int) result(4);
        output.segment = (int) result(5);
        output.closest = result(6);
        output.projected = result(7);
        output.busy = result(8) != 0;
        output.braking = result(9) != 0;
        output.targetVelocity = result(10);
    }

    private double result(int index) {
        return io.getDouble(OUTPUT + index * Double.BYTES);
    }

    public static final class Output {
        public final double[] wheels = new double[4];
        public int action, mode, segment;
        public double closest, projected, targetVelocity;
        public boolean busy, braking;
    }

    private long requireHandle() {
        if (handle == 0) throw new IllegalStateException("Follower is closed");
        return handle;
    }

    private static void check(int status) {
        if (status < 0) throw new IllegalStateException("Native follower rejected the operation");
    }

    @Override
    public synchronized void close() {
        if (handle != 0) {
            nativeClose(handle);
            handle = 0;
        }
    }

    private static native int nativeVersion();
    private static native long nativeCreate(double powerLimit, double[] tuning);
    private static native void nativeClose(long handle);
    private static native int nativeFollow(long handle, double[] path);
    private static native int nativeCommand(long handle, int command, double a, double b,
                                            double c, int scaled);
    private static native int nativeTick(long handle, ByteBuffer io);
}
