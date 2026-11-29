package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.robot.FlywheelCharacterization;
import org.junit.Test;

import java.io.IOException;
import java.io.StringWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public final class SimFlywheelTraceTest {
    @Test public void recordsSpinUpAndCoastInCompetitionEncoderUnits() throws IOException {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        AtomicLong time = new AtomicLong();
        StringWriter csv = new StringWriter();
        assertTrue(FlywheelCharacterization.record(hardware.flywheel, hardware::getVoltage,
                time::get, () -> true, () -> advance(hardware, time), csv));
        String[] lines = csv.toString().split("\n");
        String[] lastPowered = lines[151].split(",");
        String[] firstCoasting = lines[152].split(",");
        String[] lastCoasting = lines[lines.length - 1].split(",");
        double poweredRpm = Double.parseDouble(lastPowered[7]);
        double coastRpm = Double.parseDouble(lastCoasting[7]);
        assertEquals("powered", lastPowered[3]);
        assertEquals("coasting", firstCoasting[3]);
        assertEquals(poweredRpm, Double.parseDouble(firstCoasting[7]), 0.01);
        assertTrue("The flywheel should spin up during the powered phase", poweredRpm > 2000);
        assertTrue("The flywheel should slow after power is removed", coastRpm < poweredRpm);
        assertEquals(hardware.flywheel.getRPM(), coastRpm, 0.001);
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);

        if (Boolean.getBoolean("biobuzz.exportFlywheelTrace")) {
            Path output = Paths.get(System.getProperty("biobuzz.driveTraceDirectory"));
            Files.createDirectories(output);
            Files.write(output.resolve("flywheel.csv"), csv.toString().getBytes(StandardCharsets.UTF_8));
        }
    }

    @Test public void stopDuringSpinUpClearsFlywheelPower() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        hardware.flywheel.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        hardware.flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        AtomicLong time = new AtomicLong();
        assertFalse(FlywheelCharacterization.record(hardware.flywheel, hardware::getVoltage, time::get,
                () -> time.get() < 100_000_000L, () -> {
                    assertEquals(FlywheelCharacterization.POWER, hardware.flywheel.getPower(), 0.0);
                    advance(hardware, time);
                }, new StringWriter()));
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals(DcMotor.RunMode.RUN_TO_POSITION, hardware.flywheel.getMode());
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, hardware.flywheel.getZeroPowerBehavior());
    }

    private static void advance(SimBiobuzzHardware hardware, AtomicLong time) {
        long step = FlywheelCharacterization.SAMPLE_INTERVAL_MS;
        hardware.advancePhysics(step * 0.001);
        time.addAndGet(step * 1_000_000);
    }
}
