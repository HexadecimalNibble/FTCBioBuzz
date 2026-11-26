import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import java.util.Collections;
import java.util.Arrays;
import java.util.Locale;
import java.util.Map;

public final class PedroOracle {
    private static final class Input implements Localizer {
        MotionState current = MotionState.zero();
        @Override public MotionState state() { return current; }
        @Override public void update() {}
        @Override public void reset() { current = MotionState.zero(); }
        @Override public void setPose(Pose pose) { current = current.withPose(pose); }
    }

    private static final class MecanumSink implements Drivetrain {
        DrivePowers output;
        int action = 1;
        @Override public void drive(DrivePowers power, boolean manual) {
            action = 2;
            output = power;
        }
        @Override public void stop() { action = 0; }
        @Override public void stop(boolean brake) { stop(); }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
        @Override public double interpolateVelocity(double forward, double strafe, double theta) {
            return 1 / (Math.abs(Math.cos(theta)) / forward + Math.abs(Math.sin(theta)) / strafe);
        }
        private double[] wheels(DrivePowers p) {
            double f = p.forward(), s = p.strafe(), t = p.turn();
            return new double[]{f - s - t, f + s + t, f + s - t, f - s + t};
        }
        @Override public double maxScaling(DrivePowers current, DrivePowers increment) {
            double[] a = wheels(current), b = wheels(increment);
            double scale = 1;
            for (int i = 0; i < a.length; i++) {
                if (Math.abs(b[i]) < 1e-9) continue;
                for (double bound : new double[]{1, -1}) {
                    double crossing = (bound - a[i]) / b[i];
                    if (crossing >= 0 && crossing < scale) scale = crossing;
                }
            }
            return scale;
        }
    }

    public static void main(String[] args) {
        boolean benchmark = args.length == 1 && args[0].equals("--benchmark");
        if (!benchmark) {
            System.out.println("case,tick,x,y,heading,vx,vy,omega,action,mode,closest,forward,strafe,turn");
        }
        double checksum = 0;
        for (int kind = 0; kind < 3; kind++) {
            Input input = new Input();
            MecanumSink sink = new MecanumSink();
            ForesightConfig config = new ForesightConfig(c -> {
                c.headingFeedback.set((target, error) -> error);
                c.forwardTranslational.set((target, error) -> 0.08 * error);
                c.strafeTranslational.set((target, error) -> 0.08 * error);
                c.brake.set(Controller.proportionalFeedforward(0.025));
                c.coast.set(Controller.proportionalFeedforward(0.025));
                c.maxAchievableForwardVelocity.set(40.0);
                c.maxAchievableStrafeVelocity.set(30.0);
                c.naturalForwardDeceleration.set(25.0);
                c.naturalStrafeDeceleration.set(35.0);
                c.linearBrakeCoefficients.set(new Matrix(new double[][]{{0, 0}, {0, 0}}));
                c.quadraticBrakeCoefficients.set(new Matrix(new double[][]{{0.02, 0}, {0, 0.02}}));
                c.headingBrakeCoefficients.set(Vector2D.zero());
            });
            Follower follower = new Follower(input, sink, new Foresight(config));
            Path line = Paths.line(new Pose(0, 0), new Pose(20, 0)).constant(0);
            Path curve = Paths.curve(new Pose(0, 0), new Pose(8, 8),
                    new Pose(14, -5), new Pose(20, 0)).constant(0.3);
            Path second = Paths.line(new Pose(20, 0), new Pose(30, 10)).constant(0.8);
            Path selected = kind == 0 ? line : kind == 1 ? curve : Paths.path(curve, second);
            MotionState[] samples = new MotionState[105];
            for (int tick = 0; tick <= 104; tick++) {
                double progress = Math.min(1, tick / 100.0);
                double x = (kind == 2 ? 30 : 20) * progress;
                double y = kind == 2 && x > 20 ? x - 20 : Math.sin(6 * progress) * (1 - progress);
                double heading = (kind == 2 ? 0.8 : kind == 1 ? 0.3 : 0) * progress;
                double vx = tick < 100 ? 4.0 * (1 - progress) : 0;
                double vy = tick < 100 ? Math.cos(progress) : 0;
                samples[tick] = MotionState.ofVelocity(new Pose(x, y, heading), new Velocity(vx, vy, 0));
            }
            int runs = benchmark ? 1400 : 1;
            int warmup = 1000;
            long[] durations = benchmark ? new long[(runs - warmup) * samples.length] : new long[0];
            int measured = 0;
            for (int run = 0; run < runs; run++) {
                follower.follow(selected);
                for (int tick = 0; tick < samples.length; tick++) {
                    input.current = samples[tick];
                    sink.action = 1;
                    sink.output = DrivePowers.zero();
                    long start = benchmark ? System.nanoTime() : 0;
                    follower.update(0.005);
                    if (benchmark && run >= warmup) durations[measured++] = System.nanoTime() - start;
                    DrivePowers power = sink.output;
                    checksum += power.forward() + power.strafe() + power.turn() + sink.action;
                    if (!benchmark) {
                        Pose pose = input.current.pose();
                        Velocity vel = input.current.velocity();
                        System.out.printf(Locale.ROOT,
                                "%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,0,%d,%s,%.17g,%.17g,%.17g,%.17g%n",
                                kind, tick, pose.x(), pose.y(), pose.heading(), vel.vx, vel.vy,
                                sink.action, follower.mode(), follower.parametricCompletion(),
                                power.forward(), power.strafe(), power.turn());
                    }
                }
            }
            if (benchmark) {
                Arrays.sort(durations);
                System.out.printf(Locale.ROOT, "java case=%d n=%d p50_ns=%d p95_ns=%d p99_ns=%d%n",
                        kind, measured, durations[measured * 50 / 100], durations[measured * 95 / 100],
                        durations[measured * 99 / 100]);
            }
        }
        if (benchmark) System.out.printf(Locale.ROOT, "java checksum=%.9f%n", checksum);
    }
}
