package org.firstinspires.ftc.teamcode.sim;

import org.codeblooded.ftcodesim.simulator.FTCodeSim;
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

    @Test public void opensNewestNonemptyAutoRecording() throws Exception {
        Path logs = temporary.newFolder().toPath();
        Files.write(logs.resolve("AutonomousMode_log_20261127_110000_000.rlog"), new byte[] {1});
        Path latest = Files.write(logs.resolve("AutonomousMode_log_20261127_120000_000.rlog"), new byte[] {1});
        Files.write(logs.resolve("TeleopMode_log_20261127_130000_000.rlog"), new byte[] {1});
        Files.createFile(logs.resolve("AutonomousMode_log_20261127_140000_000.rlog"));
        assertEquals(latest, AutoRecordings.latest(logs).get());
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
