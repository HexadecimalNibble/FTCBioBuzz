import org.firstinspires.ftc.teamcode.pathing.NativeFollower;
import org.firstinspires.ftc.teamcode.pathing.PathBuilder;

/** Exercises the TeamCode API against the real host JNI library. */
public final class NativeSmoke {
    public static void main(String[] args) {
        PathBuilder path = new PathBuilder().segment(PathBuilder.Heading.CONSTANT,
                0, 0, 0, 0, 12, 0);
        NativeFollower follower = new NativeFollower(0.20);
        NativeFollower.Output output = new NativeFollower.Output();
        try {
            follower.follow(path);
            follower.tick(2, 0, 0, 0, 0, 0, output);
            check(output.action == NativeFollower.DRIVE, "follow action");
            for (double wheel : output.wheels) check(Math.abs(wheel - 0.20) < 1e-12, "limited wheel");
            check(Math.abs(output.closest - 1.0 / 6.0) < 1e-12, "closest parameter");

            follower.tick(12, 0, 0, 0, 0, 0, output);
            check(output.action == NativeFollower.DRIVE, "terminal zero command");
            for (double wheel : output.wheels) check(wheel == 0, "terminal wheel");
            follower.tick(12, 0, 0, 0, 0, 0, output);
            check(output.action == NativeFollower.KEEP, "hold transition");

            follower.manual(0.2, 0, 0);
            follower.tick(12, 0, 0, 0, 0, 0, output);
            check(Math.abs(output.wheels[0] - 0.04) < 1e-12, "manual wheel");
            follower.stop();
            follower.tick(12, 0, 0, 0, 0, 0, output);
            check(output.action == NativeFollower.STOP, "stop action");
        } finally {
            follower.close();
            follower.close();
        }
        try {
            follower.stop();
            throw new AssertionError("Closed handle accepted a command");
        } catch (IllegalStateException expected) {
            System.out.println("JNI smoke passed");
        }
    }

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }
}
