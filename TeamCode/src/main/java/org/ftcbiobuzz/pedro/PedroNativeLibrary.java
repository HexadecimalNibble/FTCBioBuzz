package org.ftcbiobuzz.pedro;

import java.io.File;
import java.nio.ByteBuffer;

/** Owns JNI in the application class loader, outside Sloth's reloadable TeamCode package. */
public final class PedroNativeLibrary {
    private static String installedDirectory;
    private static boolean loaded;

    private PedroNativeLibrary() {}

    public static synchronized void setInstalledDirectory(String directory) {
        installedDirectory = directory;
    }

    public static synchronized void load() {
        if (loaded) return;
        if (installedDirectory == null) {
            System.loadLibrary("pedro_android");
        } else {
            // Use the directory selected by Android for the current process ABI.
            File library = new File(installedDirectory, System.mapLibraryName("pedro_android"));
            System.load(library.getAbsolutePath());
        }
        loaded = true;
    }

    public static native int nativeVersion();
    public static native long nativeCreate(double powerLimit, double[] tuning);
    public static native void nativeClose(long handle);
    public static native int nativeFollow(long handle, double[] path);
    public static native int nativeCommand(long handle, int command, double a, double b,
                                            double c, int scaled);
    public static native int nativeTick(long handle, ByteBuffer io);

    public static native boolean prepareProjection(double[] points, ByteBuffer projection);
    public static native double project(ByteBuffer projection, double x, double y, double guess);
}
