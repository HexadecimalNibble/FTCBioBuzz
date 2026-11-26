package org.firstinspires.ftc.teamcode.pathing;

import java.io.File;

/** Loads the JNI library into the TeamCode class loader. */
public final class PedroNativeLibrary {
    private static String installedDirectory;
    private static boolean loaded;

    private PedroNativeLibrary() {}

    public static synchronized void setInstalledDirectory(String directory) {
        installedDirectory = directory;
    }

    static synchronized void load() {
        if (loaded) return;
        if (installedDirectory == null) {
            System.loadLibrary("pedro_android");
        } else {
            // Sloth's class loader can omit the app's native-library directory.
            File library = new File(installedDirectory, System.mapLibraryName("pedro_android"));
            System.load(library.getAbsolutePath());
        }
        loaded = true;
    }
}
