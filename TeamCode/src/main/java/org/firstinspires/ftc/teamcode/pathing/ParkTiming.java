package org.firstinspires.ftc.teamcode.pathing;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Arrays;
import java.util.Locale;
import java.util.function.LongConsumer;

/** Collects only HiveUp park timings on the OpMode thread. */
public final class ParkTiming {
    private static final String TAG = "PedroParkTiming";
    private static final int CAPACITY = 4096;

    private final Samples projection = new Samples("projection");
    private final Samples update = new Samples("follower_update");
    private final Samples period = new Samples("follower_period");
    private final Samples pinpoint = new Samples("pinpoint_update");
    private final Samples motor = new Samples("drive_submission");
    private Pose endpoint;
    private long elapsed;
    private boolean completed;
    private boolean reported;
    private boolean active;
    private long started;
    private long previousUpdate;
    private Pose target;
    private String configuration;

    public LongConsumer projectionRecorder() {
        return elapsed -> { if (active) projection.add(elapsed); };
    }

    public boolean active() {
        return active;
    }

    public void begin(Pose target, String configuration) {
        if (active || endpoint != null) return;
        this.target = target;
        this.configuration = configuration;
        started = System.nanoTime();
        active = true;
    }

    public long beginUpdate() {
        if (!active) return 0;
        long now = System.nanoTime();
        if (previousUpdate != 0) period.add(now - previousUpdate);
        previousUpdate = now;
        return now;
    }

    public void endUpdate(long start) {
        if (start != 0) update.add(System.nanoTime() - start);
    }

    public void pinpoint(long elapsed) {
        pinpoint.add(elapsed);
    }

    public void drive(long elapsed) {
        motor.add(elapsed);
    }

    public void finish(Pose pose, boolean completed) {
        if (!active) return;
        elapsed = System.nanoTime() - started;
        active = false;
        endpoint = pose;
        this.completed = completed;
    }

    public void report() {
        if (endpoint == null || reported) return;
        reported = true;
        double error = Math.hypot(endpoint.x() - target.x(), endpoint.y() - target.y());
        double headingError = Math.toDegrees(Math.abs(Math.IEEEremainder(
                endpoint.heading() - target.heading(), 2 * Math.PI)));
        RobotLog.ii(TAG, "run=%s %s completed=%s park_ms=%.3f odo_error_in=%.3f odo_heading_error_deg=%.2f",
                started, configuration, completed, elapsed / 1e6, error, headingError);
        for (Samples samples : new Samples[]{projection, update, period, pinpoint, motor}) {
            RobotLog.ii(TAG, "%s", samples.summary(started));
        }
    }

    public void display(Telemetry telemetry) {
        if (endpoint == null) return;
        telemetry.addData("Configuration", configuration);
        telemetry.addData("Result", completed ? "Park completed" : "Park interrupted or timed out");
        telemetry.addData("Park (s)", "%.2f", elapsed / 1e9);
        telemetry.addData("Odometry endpoint error (in)", "%.2f",
                Math.hypot(endpoint.x() - target.x(), endpoint.y() - target.y()));
        telemetry.addData("p95 projection (us)", projection.size == 0 ? "n/a" : projection.quantile(95));
        telemetry.addData("p95 follower update (us)", update.size == 0 ? "n/a" : update.quantile(95));
        telemetry.addData("p95 loop period (us)", period.size == 0 ? "n/a" : period.quantile(95));
        telemetry.addData("p95 Pinpoint update (us)", pinpoint.size == 0 ? "n/a" : pinpoint.quantile(95));
        telemetry.addData("p95 drive submission (us)", motor.size == 0 ? "n/a" : motor.quantile(95));
    }

    private static final class Samples {
        private final String name;
        private final long[] values = new long[CAPACITY];
        private int size;
        private int dropped;

        Samples(String name) {
            this.name = name;
        }

        void add(long value) {
            if (size < values.length) values[size++] = value;
            else dropped++;
        }

        String summary(long run) {
            if (size == 0) return "run=" + run + " metric=" + name + " n=0";
            Arrays.sort(values, 0, size);
            return String.format(Locale.ROOT,
                    "run=%d metric=%s n=%d dropped=%d p50_us=%.3f p95_us=%.3f p99_us=%.3f",
                    run, name, size, dropped, quantile(50), quantile(95), quantile(99));
        }

        private double quantile(int percentile) {
            return values[(size * percentile + 99) / 100 - 1] / 1000.0;
        }
    }
}
