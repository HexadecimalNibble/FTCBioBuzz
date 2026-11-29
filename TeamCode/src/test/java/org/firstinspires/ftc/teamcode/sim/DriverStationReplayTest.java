package org.firstinspires.ftc.teamcode.sim;

import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.rlog.RLOGEncoder;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.jar.JarEntry;
import java.util.jar.JarInputStream;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assume.assumeTrue;

public final class DriverStationReplayTest {
    @Rule public TemporaryFolder temporary = new TemporaryFolder();

    @Test public void opensNewestAutoRecordingThatActuallyStarted() throws Exception {
        Path logs = temporary.newFolder().toPath();
        writeRun(logs.resolve("AutonomousMode_log_20261127_110000_000.rlog"), true);
        Path latest = logs.resolve("AutonomousMode_log_20261127_120000_000.rlog");
        writeRun(latest, true);
        writeRun(logs.resolve("TeleopMode_log_20261127_130000_000.rlog"), true);
        writeRun(logs.resolve("AutonomousMode_log_20261127_133000_000.rlog"), false);
        Files.createFile(logs.resolve("AutonomousMode_log_20261127_140000_000.rlog"));
        assertEquals(latest, AutoRecordings.latest(logs).get());
    }

    private static void writeRun(Path log, boolean started) throws Exception {
        RLOGEncoder encoder = new RLOGEncoder();
        LogTable first = new LogTable(0);
        first.put("RealOutputs/OpModeControls/isStarted", started);
        encoder.encodeTable(first, true);
        Files.write(log, encoder.getOutput().array());
    }

    @Test public void noRecordingsYet() throws Exception {
        Path logs = temporary.newFolder().toPath();
        assertFalse(AutoRecordings.latest(logs).isPresent());
        assertFalse(AutoRecordings.latest(logs.resolve("missing")).isPresent());
    }

    @Test public void interactiveSimulatorUsesReplayLauncher() throws Exception {
        assumeTrue(Boolean.getBoolean("biobuzz.interactiveSim"));
        try (InputStream asset = FTCodeSim.class.getClassLoader()
                .getResourceAsStream("assets/DriverStationWindow-all.jar")) {
            assertNotNull(asset);
            try (JarInputStream launcher = new JarInputStream(asset)) {
                assertEquals("org.firstinspires.ftc.teamcode.sim.DriverStationReplay",
                        launcher.getManifest().getMainAttributes().getValue("Main-Class"));
                JarEntry entry;
                do {
                    entry = launcher.getNextJarEntry();
                } while (entry != null && !entry.getName().equals("biobuzz-auto-replay.json"));
                assertNotNull("Replay launcher should include the field layout", entry);
            }
        }
    }
}
