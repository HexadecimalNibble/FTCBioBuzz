package org.firstinspires.ftc.teamcode.pathing;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.TValue;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import java.nio.ByteBuffer;
import java.util.function.LongConsumer;
import org.ftcbiobuzz.pedro.PedroNativeLibrary;

/** Uses Pedro's curve as the public API and Rust for repeated nearest-point queries. */
public final class RustPaths {
    private static boolean reportedEnabled;
    private static boolean reportedFallback;

    private RustPaths() {}

    public static Path curve(Pose... points) {
        return curve(true, null, points);
    }

    public static Path curve(boolean useRust, LongConsumer timing, Pose... points) {
        if (!useRust || points.length > 32) return javaCurve(timing, points);
        try {
            PedroNativeLibrary.load();
            NativeBezier curve = new NativeBezier(timing, points);
            // Resolve the projection JNI symbol during INIT as well as the setup symbol.
            PedroNativeLibrary.project(curve.projection, points[0].x(), points[0].y(), 0);
            reportEnabled();
            return Paths.path(curve);
        } catch (LinkageError | IllegalStateException failure) {
            reportFallback(failure);
            return javaCurve(timing, points);
        }
    }

    public static boolean usesRust(Path path) {
        return path.curve instanceof NativeBezier;
    }

    private static Path javaCurve(LongConsumer timing, Pose[] points) {
        return timing == null ? Paths.curve(points) : Paths.path(new TimedBezier(timing, points));
    }

    private static synchronized void reportEnabled() {
        if (!reportedEnabled) {
            System.out.println("Pedro Rust projection enabled");
            reportedEnabled = true;
        }
    }

    private static synchronized void reportFallback(Throwable failure) {
        if (!reportedFallback) {
            System.err.println("Pedro Rust unavailable, using Java projection: " + failure);
            reportedFallback = true;
        }
    }

    private static class TimedBezier extends BezierCurve {
        private final LongConsumer timing;

        TimedBezier(LongConsumer timing, Pose[] points) {
            super(points);
            this.timing = timing;
        }

        @Override
        public final double closestParameter(Vector2D position, double guess) {
            if (timing == null) return projectPoint(position, guess);
            long start = System.nanoTime();
            double result = projectPoint(position, guess);
            timing.accept(System.nanoTime() - start);
            return result;
        }

        double projectPoint(Vector2D position, double guess) {
            return super.closestParameter(position, guess);
        }
    }

    private static final class NativeBezier extends TimedBezier {
        private final ByteBuffer projection;

        NativeBezier(LongConsumer timing, Pose[] points) {
            super(timing, points);
            double[] xy = new double[points.length * 2];
            for (int i = 0; i < points.length; i++) {
                xy[i * 2] = points[i].x();
                xy[i * 2 + 1] = points[i].y();
            }
            projection = ByteBuffer.allocateDirect((points.length + 11) * 2 * Double.BYTES);
            if (!PedroNativeLibrary.prepareProjection(xy, projection)) {
                throw new IllegalStateException("Could not prepare Rust Bézier projection");
            }
        }

        @Override
        double projectPoint(Vector2D position, double guess) {
            TValue.check(guess);
            return PedroNativeLibrary.project(projection, position.x(), position.y(), guess);
        }
    }
}
