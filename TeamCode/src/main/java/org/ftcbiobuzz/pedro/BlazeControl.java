package org.ftcbiobuzz.pedro;

/** JNI methods owned by the same application loader as BlazeFTC. */
public final class BlazeControl {
    private BlazeControl() {}

    public static native boolean hasModule(int address);

    /** NaN leaves that physical port untouched. */
    public static native boolean writeDrive(int address, double p0, double p1, double p2, double p3);
    public static native boolean prepareFastTeleop(int pinpoint, int bus, int shooter, int port, boolean reverse, int bulkDepth, boolean refillOnReply);
    public static native boolean setShooter(double radiansPerSecond, double p, double d, double kv);
    public static native int readFastTeleop(double[] snapshot);
    public static native void readFastTiming(double[] timing);
    public static native void stopFastTeleop();
}