package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.pedro.DriveCharacterization;
import org.firstinspires.ftc.teamcode.pedro.DriveCharacterization.Axis;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.junit.Test;

import java.io.BufferedWriter;
import java.io.IOException;
import java.io.StringWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

public final class SimDriveTraceTest {
    @Test public void exportAccelerationMeasurementProfiles() throws IOException {
        assumeTrue(Boolean.getBoolean("biobuzz.exportDriveTrace"));
        Path output = Paths.get(System.getProperty("biobuzz.driveTraceDirectory"));
        Files.createDirectories(output);
        for (Axis axis : Axis.values()) {
            export(output.resolve(axis.name().toLowerCase(Locale.ROOT) + ".csv"), axis);
        }
    }

    @Test public void stoppingAnInProgressMeasurementClearsDrivePower() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        Follower follower = PedroConstants.create(hardware);
        AtomicLong time = new AtomicLong();
        assertFalse(DriveCharacterization.record(follower, Axis.FORWARD, hardware::getVoltage,
                time::get, () -> time.get() < 100_000_000L, () -> {
                    assertTrue(hardware.get(DcMotorEx.class, "LFMotor").getPower() > 0);
                    advance(hardware, time);
                }, new StringWriter()));
        for (String name : new String[] {"LFMotor", "RFMotor", "LBMotor", "RBMotor"}) {
            assertEquals(name, 0.0, hardware.get(DcMotorEx.class, name).getPower(), 0.0);
        }
    }

    private void export(Path output, Axis axis) throws IOException {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        // Use a diagonal for translation so the full powered and braking phases fit on the field.
        MotionVector start = axis == Axis.TURN ? new MotionVector(65, 35, 0)
                : new MotionVector(16, 16, axis == Axis.FORWARD ? Math.PI / 4 : -Math.PI / 4);
        hardware.drive.setPosition(start);
        Follower follower = PedroConstants.create(hardware);
        follower.setPose(Pose.zero());
        AtomicLong time = new AtomicLong();
        try (BufferedWriter csv = Files.newBufferedWriter(output)) {
            assertTrue(DriveCharacterization.record(follower, axis, hardware::getVoltage, time::get,
                    () -> true, () -> advance(hardware, time), csv));
        }
    }

    private static void advance(SimBiobuzzHardware hardware, AtomicLong time) {
        long stepMillis = DriveCharacterization.SAMPLE_INTERVAL_MS;
        hardware.advancePhysics(stepMillis * 0.001);
        time.addAndGet(stepMillis * 1_000_000);
    }
}
