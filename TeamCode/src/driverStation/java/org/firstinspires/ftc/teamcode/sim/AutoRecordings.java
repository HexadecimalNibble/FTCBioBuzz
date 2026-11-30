package org.firstinspires.ftc.teamcode.sim;

import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.rlog.RLOGDecoder;
import org.psilynx.psikit.core.rlog.RLOGEncoder;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.Iterator;
import java.util.Optional;
import java.util.stream.Stream;

final class AutoRecordings {
    private static final String STARTED = "RealOutputs/OpModeControls/isStarted";
    private static final String STOPPED = "RealOutputs/OpModeControls/isStopped";

    private AutoRecordings() {}

    static Optional<Path> latest(Path directory) throws IOException {
        if (!Files.isDirectory(directory)) return Optional.empty();
        try (Stream<Path> logs = Files.list(directory)) {
            Iterator<Path> candidates = logs.filter(path -> path.getFileName().toString().matches(
                            "AutonomousMode_log_[0-9]{8}_[0-9]{6}_[0-9]{3}\\.rlog"))
                    .filter(path -> Files.isRegularFile(path) && path.toFile().length() > 0)
                    .sorted(Comparator.comparing((Path path) -> path.getFileName().toString()).reversed())
                    .iterator();
            while (candidates.hasNext()) {
                Path candidate = candidates.next();
                if (containsStart(candidate)) return Optional.of(candidate);
            }
        }
        return Optional.empty();
    }

    private static boolean containsStart(Path path) throws IOException {
        RLOGDecoder decoder = new RLOGDecoder();
        try (DataInputStream input = new DataInputStream(new BufferedInputStream(Files.newInputStream(path)))) {
            for (LogTable row; (row = decoder.decodeTable(input)) != null;) {
                if (isRunning(row)) return true;
            }
        }
        return false;
    }

    static Path prepareReplay(Path source) throws IOException {
        Path replay = Files.createTempFile("biobuzz-auto-started-", ".rlog");
        replay.toFile().deleteOnExit();
        try {
            writeStartedReplay(source, replay);
            return replay;
        } catch (IOException | RuntimeException failure) {
            try {
                Files.deleteIfExists(replay);
            } catch (IOException cleanupFailure) {
                failure.addSuppressed(cleanupFailure);
            }
            throw failure;
        }
    }

    static void writeStartedReplay(Path source, Path destination) throws IOException {
        RLOGDecoder decoder = new RLOGDecoder();
        RLOGEncoder encoder = new RLOGEncoder();
        double startedAt = Double.NaN;
        try (DataInputStream input = new DataInputStream(new BufferedInputStream(Files.newInputStream(source)));
             OutputStream output = new BufferedOutputStream(Files.newOutputStream(destination))) {
            for (LogTable row; (row = decoder.decodeTable(input)) != null;) {
                if (Double.isNaN(startedAt)) {
                    if (!isRunning(row)) continue;
                    startedAt = row.getTimestamp();
                }
                // Each decoded row contains the accumulated values, including the schemas from INIT.
                LogTable replay = LogTable.clone(row);
                replay.setTimestamp(row.getTimestamp() - startedAt);
                encoder.encodeTable(replay, true);
                output.write(encoder.getOutput().array());
                if (row.get(STOPPED, false)) break;
            }
        }
        if (Double.isNaN(startedAt)) throw new IOException("The Auto recording has no started frames.");
    }

    private static boolean isRunning(LogTable row) {
        return row.get(STARTED, false) && !row.get(STOPPED, false);
    }
}
