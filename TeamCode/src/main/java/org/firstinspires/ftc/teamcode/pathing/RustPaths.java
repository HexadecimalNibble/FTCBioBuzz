package org.firstinspires.ftc.teamcode.pathing;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import java.nio.ByteBuffer;

/** Uses Pedro's curve as the public API and Rust for repeated nearest-point queries. */
public final class RustPaths {
    static {
        System.loadLibrary("pedro_android");
    }

    private RustPaths() {}

    public static Path curve(Pose... points) {
        if (points.length > 32) return Paths.curve(points);
        return Paths.path(new NativeBezier(points));
    }

    private static final class NativeBezier extends BezierCurve {
        private final ByteBuffer projection;

        NativeBezier(Pose[] points) {
            super(points);
            double[] xy = new double[points.length * 2];
            for (int i = 0; i < points.length; i++) {
                xy[i * 2] = points[i].x();
                xy[i * 2 + 1] = points[i].y();
            }
            projection = ByteBuffer.allocateDirect((points.length + 11) * 2 * Double.BYTES);
            if (!prepareProjection(xy, projection)) {
                throw new IllegalArgumentException("Could not prepare Rust Bézier projection");
            }
        }

        @Override
        public double closestParameter(Vector2D position, double guess) {
            return project(projection, position.x(), position.y(), guess);
        }
    }

    private static native boolean prepareProjection(double[] points, ByteBuffer projection);
    private static native double project(ByteBuffer projection, double x, double y, double guess);
}
