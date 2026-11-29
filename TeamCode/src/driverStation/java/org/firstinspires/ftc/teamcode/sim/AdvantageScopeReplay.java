package org.firstinspires.ftc.teamcode.sim;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

final class AdvantageScopeReplay {
    private static final Pattern VERSION = Pattern.compile("^(\\d+\\.\\d+\\.\\d+)(?:\\.0)?$");
    private static final String LAYOUT = "/biobuzz-auto-replay.json";

    private AdvantageScopeReplay() {}

    static void open(Path executable, Path log) throws IOException {
        String stateName = stateFileName(executable);
        if (stateName == null) {
            start(executable.toString(), log.toString());
            return;
        }

        // Give this replay its own profile so the startup layout never replaces user settings.
        Path profile = Files.createTempDirectory("biobuzz-auto-replay-");
        try {
            try (InputStream layout = AdvantageScopeReplay.class.getResourceAsStream(LAYOUT)) {
                if (layout == null) throw new IOException("The Biobuzz replay layout is missing.");
                Files.copy(layout, profile.resolve(stateName));
            }
            Process viewer = start(executable.toString(), "--user-data-dir=" + profile, log.toString());
            viewer.onExit().thenRun(() -> deleteProfile(profile));
        } catch (IOException error) {
            deleteProfile(profile);
            throw error;
        }
    }

    private static Process start(String... command) throws IOException {
        return new ProcessBuilder(command)
                .redirectErrorStream(true)
                .redirectOutput(ProcessBuilder.Redirect.DISCARD)
                .start();
    }

    private static String stateFileName(Path executable) {
        ProcessBuilder versionQuery = new ProcessBuilder("powershell.exe", "-NoProfile", "-NonInteractive",
                "-Command", "[Diagnostics.FileVersionInfo]::GetVersionInfo($env:BIOBUZZ_REPLAY_APP).ProductVersion")
                .redirectError(ProcessBuilder.Redirect.DISCARD);
        versionQuery.environment().put("BIOBUZZ_REPLAY_APP", executable.toString());
        try {
            Process version = versionQuery.start();
            try {
                if (!version.waitFor(3, TimeUnit.SECONDS) || version.exitValue() != 0) return null;
                String value = new String(version.getInputStream().readAllBytes(), StandardCharsets.UTF_8).strip();
                Matcher match = VERSION.matcher(value);
                return match.matches() ? "state-" + match.group(1).replace('.', '_') + ".json" : null;
            } finally {
                if (version.isAlive()) version.destroyForcibly();
            }
        } catch (IOException error) {
            return null;
        } catch (InterruptedException error) {
            Thread.currentThread().interrupt();
            return null;
        }
    }

    private static void deleteProfile(Path profile) {
        try (Stream<Path> paths = Files.walk(profile)) {
            paths.sorted(Comparator.reverseOrder()).forEach(path -> {
                try {
                    Files.deleteIfExists(path);
                } catch (IOException ignored) {
                    // Electron can hold a cache file open briefly after the main process exits.
                }
            });
        } catch (IOException ignored) {
            // This temporary profile can be discarded independently of the recording.
        }
    }
}
