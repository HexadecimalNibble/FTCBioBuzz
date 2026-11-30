package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.codeblooded.ftcodesim.input.Keys;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.rlog.RLOGDecoder;
import org.psilynx.psikit.core.rlog.RLOGEncoder;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Rotation2d;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.InputStream;
import java.io.DataInputStream;
import java.io.OutputStream;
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
import static org.junit.Assert.assertNull;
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

    @Test public void autoPlaybackStartsAtThePlacedRobotAndEndsAtStop() throws Exception {
        Path source = temporary.newFile("full-auto.rlog").toPath();
        Path replay = temporary.newFile("started-auto.rlog").toPath();
        String poseKey = "RealOutputs/Mecanum/position ftc coords (m)";
        String startedKey = "RealOutputs/OpModeControls/isStarted";
        String stoppedKey = "RealOutputs/OpModeControls/isStopped";
        String releaseTimeKey = "RealOutputs/Biobuzz/Shot releases/1/Plant release time since INIT (seconds)";
        Pose2d startPose = new Pose2d(1, 2, new Rotation2d());
        Pose2d finalPose = new Pose2d(1, 2.3, new Rotation2d());
        RLOGEncoder encoder = new RLOGEncoder();
        try (OutputStream output = Files.newOutputStream(source)) {
            LogTable row = new LogTable(1);
            row.put(poseKey, new Pose2d());
            row.put("RealOutputs/Field", "BIOBUZZ");
            row.put(startedKey, false);
            row.put(stoppedKey, false);
            writeFrame(output, encoder, row);
            row.setTimestamp(3);
            row.put(poseKey, startPose);
            writeFrame(output, encoder, row);
            row.setTimestamp(4);
            row.put(startedKey, true);
            writeFrame(output, encoder, row);
            row.setTimestamp(4.5);
            row.put(poseKey, finalPose);
            row.put(stoppedKey, true);
            row.put(releaseTimeKey, 3.3);
            writeFrame(output, encoder, row);
            row.setTimestamp(5);
            row.put(poseKey, new Pose2d());
            writeFrame(output, encoder, row);
        }

        byte[] original = Files.readAllBytes(source);
        AutoRecordings.writeStartedReplay(source, replay);
        RLOGDecoder decoder = new RLOGDecoder();
        try (DataInputStream input = new DataInputStream(Files.newInputStream(replay))) {
            LogTable first = decoder.decodeTable(input);
            assertEquals(0, first.getTimestamp(), 0);
            assertTrue(first.get(startedKey, false));
            assertEquals(startPose, first.get(poseKey, Pose2d.struct, new Pose2d()));
            assertEquals("BIOBUZZ", first.get("RealOutputs/Field", ""));

            LogTable last = decoder.decodeTable(input);
            assertEquals(0.5, last.getTimestamp(), 0);
            assertTrue(last.get(stoppedKey, false));
            assertEquals(finalPose, last.get(poseKey, Pose2d.struct, new Pose2d()));
            assertEquals(3.3, last.get(releaseTimeKey, -1.0), 0);
            assertNull(decoder.decodeTable(input));
        }
        assertTrue(Arrays.equals(original, Files.readAllBytes(source)));
    }

    private static void writeFrame(OutputStream output, RLOGEncoder encoder, LogTable row) throws Exception {
        encoder.encodeTable(LogTable.clone(row), true);
        output.write(encoder.getOutput().array());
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
