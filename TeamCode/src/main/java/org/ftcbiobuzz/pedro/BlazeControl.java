package org.ftcbiobuzz.pedro;

/** JNI methods owned by the same application loader as BlazeFTC. */
public final class BlazeControl {
    private BlazeControl() {}

    public static native boolean hasModule(int address);

    /** NaN leaves that physical port untouched. */
    public static native boolean writeDrive(int address, double p0, double p1, double p2, double p3);
}
