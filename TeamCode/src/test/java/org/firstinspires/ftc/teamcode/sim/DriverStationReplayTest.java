package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.codeblooded.ftcodesim.input.Keys;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.rlog.RLOGEncoder;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.InputStream;
import java.lang.reflect.Modifier;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;
import java.util.jar.JarEntry;
import java.util.jar.JarInputStream;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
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

    @Test public void losingFocusReleasesEveryHeldKeyAndAllowsTheNextPress() {
        Set<Integer> keys = new HashSet<>(Arrays.asList(Keys.W, Keys.F));
        Set<Integer> released = new HashSet<>();
        DriverStationKeyboard keyboard = new DriverStationKeyboard(keys, key -> assertTrue(released.add(key)));

        keyboard.releaseAll();
        assertEquals(new HashSet<>(Arrays.asList(Keys.W, Keys.F)), released);
        assertTrue(keys.isEmpty());
        keyboard.releaseAll();

        released.clear();
        assertTrue(keys.add(Keys.W));
        keyboard.releaseAll();
        assertEquals(Collections.singleton(Keys.W), released);
    }

    @Test public void focusLossReturnsKeyboardDriveToNeutral() throws Exception {
        Set<Integer> heldAtStation = new HashSet<>(Arrays.asList(Keys.W, Keys.U));
        Set<Integer> heldAtSimulator = new HashSet<>(heldAtStation);
        Gamepad gamepad = new Gamepad();
        SimNextOpMode.Keyboard mapping = new SimNextOpMode.Keyboard();
        gamepad.fromByteArray(mapping.getByteArray(heldAtSimulator));
        assertEquals(-1.0, gamepad.left_stick_y, 0.0);
        assertEquals(1.0, gamepad.left_trigger, 0.0);

        new DriverStationKeyboard(heldAtStation, heldAtSimulator::remove).releaseAll();
        gamepad.fromByteArray(mapping.getByteArray(heldAtSimulator));
        assertEquals(0.0, gamepad.left_stick_y, 0.0);
        assertEquals(0.0, gamepad.left_trigger, 0.0);
    }

    @Test public void interactiveSimulatorUsesReplayLauncher() throws Exception {
        assumeTrue(Boolean.getBoolean("biobuzz.interactiveSim"));
        try (InputStream asset = FTCodeSim.class.getClassLoader()
                .getResourceAsStream("assets/DriverStationWindow-all.jar")) {
            assertNotNull(asset);
            try (JarInputStream launcher = new JarInputStream(asset)) {
                assertEquals("org.firstinspires.ftc.teamcode.sim.DriverStationReplay",
                        launcher.getManifest().getMainAttributes().getValue("Main-Class"));
                Set<String> entries = new HashSet<>();
                for (JarEntry entry; (entry = launcher.getNextJarEntry()) != null;) {
                    entries.add(entry.getName());
                }
                assertTrue("Replay launcher should include the field layout", entries.contains("biobuzz-auto-replay.json"));
                assertTrue("Driver Station should include keyboard focus handling",
                        entries.contains("org/firstinspires/ftc/teamcode/sim/DriverStationKeyboard.class"));
            }
        }
    }

    @Test public void packagedDriverStationSerializesPacketWrites() throws Exception {
        assumeTrue(Boolean.getBoolean("biobuzz.interactiveSim"));
        Path jar = temporary.newFile("station.jar").toPath();
        try (InputStream asset = FTCodeSim.class.getClassLoader()
                .getResourceAsStream("assets/DriverStationWindow-all.jar")) {
            assertNotNull(asset);
            Files.copy(asset, jar, StandardCopyOption.REPLACE_EXISTING);
        }
        try (URLClassLoader station = new URLClassLoader(new URL[] {jar.toUri().toURL()}, null)) {
            Class<?> connection = station.loadClass("org.codeblooded.driverstation.DriverStationConnection");
            Class<?> packet = station.loadClass("org.codeblooded.driverstation.packets.Packet");
            assertTrue("Keyboard and controller threads must hold the same lock for the whole packet",
                    Modifier.isSynchronized(connection.getDeclaredMethod("send", packet).getModifiers()));
        }
    }
}
