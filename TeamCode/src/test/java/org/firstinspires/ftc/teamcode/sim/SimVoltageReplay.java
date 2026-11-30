package org.firstinspires.ftc.teamcode.sim;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

final class SimVoltageReplay {
    private static final long PHYSICS_STEP_NANOS = 5_000_000L;
    private static final String HEADER = "elapsed_seconds,battery_voltage";

    static SimBiobuzzHardware hardwareFor(String traceFile, LongSupplier time) throws IOException {
        DoubleSupplier source = sourceFor(traceFile, time);
        return source == null ? new SimBiobuzzHardware() : SimBiobuzzHardware.withVoltageSource(source);
    }

    static DoubleSupplier sourceFor(String traceFile, LongSupplier time) throws IOException {
        String directory = System.getProperty("biobuzz.simVoltageTraceDir", "");
        if (!directory.isEmpty()) {
            Path profile = Paths.get(directory, traceFile);
            if (Files.exists(profile)) return read(profile, time);
        }
        return null;
    }

    static DoubleSupplier read(Path profile, LongSupplier time) throws IOException {
        List<String> lines = Files.readAllLines(profile);
        if (lines.size() < 3 || !HEADER.equals(lines.get(0))) {
            throw new IOException("Invalid replay header or insufficient samples in " + profile);
        }
        NavigableMap<Long, Double> points = new TreeMap<>();
        long previousTime = -1;
        for (int i = 1; i < lines.size(); i++) {
            String[] fields = lines.get(i).split(",", -1);
            if (fields.length != 2) throw new IOException("Invalid voltage replay row " + (i + 1));
            double seconds;
            double volts;
            try {
                seconds = Double.parseDouble(fields[0]);
                volts = Double.parseDouble(fields[1]);
            } catch (NumberFormatException error) {
                throw new IOException("Invalid voltage replay row " + (i + 1), error);
            }
            long nanos = Math.round(seconds * 1e9);
            if (!Double.isFinite(seconds) || seconds < 0 || nanos <= previousTime
                    || !Double.isFinite(volts) || volts <= 0) {
                throw new IOException("Invalid time or voltage at " + profile + ":" + (i + 1));
            }
            points.put(nanos, volts);
            previousTime = nanos;
        }
        if (points.firstKey() != 0) throw new IOException("Voltage replay must start at time zero: " + profile);
        return () -> voltageAt(points, time.getAsLong(), profile);
    }

    private static double voltageAt(NavigableMap<Long, Double> points, long time, Path profile) {
        Map.Entry<Long, Double> before = points.floorEntry(time);
        Map.Entry<Long, Double> after = points.ceilingEntry(time);
        if (before == null || after == null) {
            throw new IllegalStateException("Voltage replay does not cover " + time * 1e-9 + " s: " + profile);
        }
        if (before.getKey().equals(after.getKey())) return before.getValue();
        double fraction = (double) (time - before.getKey()) / (after.getKey() - before.getKey());
        return before.getValue() * (1 - fraction) + after.getValue() * fraction;
    }

    static void advanceSample(SimBiobuzzHardware hardware, AtomicLong time, long millis) {
        for (long remaining = millis * 1_000_000; remaining > 0;) {
            long step = Math.min(remaining, PHYSICS_STEP_NANOS);
            hardware.advancePhysics(step * 1e-9);
            time.addAndGet(step);
            remaining -= step;
        }
    }
}
