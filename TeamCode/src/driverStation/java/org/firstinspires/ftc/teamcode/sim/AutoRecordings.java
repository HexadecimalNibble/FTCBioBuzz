package org.firstinspires.ftc.teamcode.sim;

import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.rlog.RLOGDecoder;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.Iterator;
import java.util.Optional;
import java.util.stream.Stream;

final class AutoRecordings {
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
                if (row.get("RealOutputs/OpModeControls/isStarted", false)) return true;
            }
        }
        return false;
    }
}
