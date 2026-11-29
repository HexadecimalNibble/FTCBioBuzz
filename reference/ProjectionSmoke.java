import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.curves.Curve;
import org.ftcbiobuzz.pedro.PedroNativeLibrary;
import org.firstinspires.ftc.teamcode.pathing.RustPaths;

import java.net.URL;
import java.net.URLClassLoader;

public final class ProjectionSmoke {
    public static void main(String[] args) throws Exception {
        Pose[] points = {new Pose(10, 8), new Pose(35, 50), new Pose(13, 96)};
        Curve javaCurve = Paths.curve(points).curve;
        PedroNativeLibrary.setInstalledDirectory(args[0]);
        Curve rustCurve = RustPaths.curve(points).curve;
        if (args.length > 1) {
            if (rustCurve.getClass() != javaCurve.getClass()) {
                throw new AssertionError("Missing native library should select Java projection");
            }
            System.out.println("Missing-library fallback passed");
            return;
        }
        if (rustCurve.getClass() == javaCurve.getClass()) {
            throw new AssertionError("Expected the Rust-backed curve from the installed directory");
        }
        long[] counts = new long[2];
        Curve timedJava = RustPaths.curve(false, elapsed -> counts[0]++, points).curve;
        Curve timedRust = RustPaths.curve(true, elapsed -> counts[1]++, points).curve;
        Vector2D testPoint = Vector2D.cartesian(16, 43);
        double reference = javaCurve.closestParameter(testPoint, 0.5);
        if (!(Math.abs(timedJava.closestParameter(testPoint, 0.5) - reference) < 1e-9)
                || !(Math.abs(timedRust.closestParameter(testPoint, 0.5) - reference) < 1e-9)
                || counts[0] != 1 || counts[1] != 1) {
            throw new AssertionError("Expected one timing sample from each projection backend");
        }
        for (Curve curve : new Curve[]{javaCurve, rustCurve}) {
            for (double invalid : new double[]{-0.1, 1.1}) {
                try {
                    curve.closestParameter(testPoint, invalid);
                    throw new AssertionError("Expected out-of-range guess to be rejected: " + invalid);
                } catch (IllegalArgumentException expected) {
                    // The two implementations share Pedro's public parameter validation.
                }
            }
        }
        int checked = 0;
        for (double x = 0; x <= 50; x += 2.5) {
            for (double y = 0; y <= 110; y += 2.5) {
                Vector2D position = Vector2D.cartesian(x, y);
                for (double seed : new double[]{0, 0.13, 0.52, 0.97, 1}) {
                    double expected = javaCurve.closestParameter(position, seed);
                    double actual = rustCurve.closestParameter(position, seed);
                    if (!(Math.abs(actual - expected) < 1e-9)) {
                        throw new AssertionError("Projection mismatch at " + x + ", " + y
                                + ", seed " + seed + ". Java " + expected + ", Rust " + actual);
                    }
                    checked++;
                }
            }
        }
        System.out.println("Rust/Java projection parity passed for " + checked + " queries");

        URL classes = ProjectionSmoke.class.getProtectionDomain().getCodeSource().getLocation();
        Class<?> first = null;
        for (int load = 0; load < 2; load++) {
            try (URLClassLoader child = new URLClassLoader(new URL[]{classes}, ProjectionSmoke.class.getClassLoader()) {
                @Override
                protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
                    if (!name.startsWith(RustPaths.class.getName())) return super.loadClass(name, resolve);
                    Class<?> type = findLoadedClass(name);
                    if (type == null) type = findClass(name);
                    if (resolve) resolveClass(type);
                    return type;
                }
            }) {
                Class<?> paths = child.loadClass(RustPaths.class.getName());
                if (paths.getClassLoader() != child || paths == first) {
                    throw new AssertionError("Expected a distinct TeamCode class");
                }
                first = paths;
                Curve loaded = ((com.pedropathing.paths.Path)
                        paths.getMethod("curve", Pose[].class).invoke(null, (Object) points)).curve;
                Vector2D query = Vector2D.cartesian(15, 42);
                if (loaded.getClass().getClassLoader() != child
                        || Math.abs(loaded.closestParameter(query, 0.5)
                            - javaCurve.closestParameter(query, 0.5)) >= 1e-9) {
                    throw new AssertionError("Reloaded TeamCode must use the shared native bridge");
                }
            }
        }
        System.out.println("Shared JNI bridge passed for two distinct TeamCode loaders");
    }
}
