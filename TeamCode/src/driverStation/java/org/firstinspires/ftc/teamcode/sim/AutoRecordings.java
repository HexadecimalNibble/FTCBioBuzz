package org.firstinspires.ftc.teamcode.sim;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.Optional;
import java.util.stream.Stream;

final class AutoRecordings {
    private AutoRecordings() {}

    static Optional<Path> latest(Path directory) throws IOException {
        if (!Files.isDirectory(directory)) return Optional.empty();
        try (Stream<Path> logs = Files.list(directory)) {
            return logs.filter(path -> path.getFileName().toString().matches(
                            "AutonomousMode_log_[0-9]{8}_[0-9]{6}_[0-9]{3}\\.rlog"))
                    .filter(path -> Files.isRegularFile(path) && path.toFile().length() > 0)
                    .max(Comparator.comparing(path -> path.getFileName().toString()));
        }
    }
}
