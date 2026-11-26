import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.curves.Curve;
import org.firstinspires.ftc.teamcode.pathing.PedroNativeLibrary;
import org.firstinspires.ftc.teamcode.pathing.RustPaths;

public final class ProjectionSmoke {
    public static void main(String[] args) {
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
    }
}
