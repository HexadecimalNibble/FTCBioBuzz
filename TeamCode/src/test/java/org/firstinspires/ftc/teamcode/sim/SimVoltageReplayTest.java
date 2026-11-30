package org.firstinspires.ftc.teamcode.sim;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.DoubleSupplier;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

public final class SimVoltageReplayTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();

    @Test public void supplyReplayChangesTheMotorResponse() throws Exception {
        Path profile = directory.newFile("sag.csv").toPath();
        Files.write(profile, "elapsed_seconds,battery_voltage\n0,13\n0.02,11\n0.5,11\n1,13\n"
                .getBytes(StandardCharsets.UTF_8));
        AtomicLong time = new AtomicLong();
        DoubleSupplier voltage = SimVoltageReplay.read(profile, time::get);
        SimBiobuzzHardware replay = SimBiobuzzHardware.withVoltageSource(voltage);
        SimBiobuzzHardware constant = new SimBiobuzzHardware(13);
        replay.flywheel.setPower(0.5);
        constant.flywheel.setPower(0.5);

        SimVoltageReplay.advanceSample(replay, time, 10);
        assertEquals(12.0, replay.getVoltage(), 0.001);
        SimVoltageReplay.advanceSample(replay, time, 490);
        constant.advancePhysics(0.5);
        assertEquals(11.0, replay.getVoltage(), 0.001);
        assertTrue("A dip in supply must affect the physical plant as well as telemetry",
                constant.flywheel.getRPM() - replay.flywheel.getRPM() > 300);

        time.set(1_000_000_000L);
        assertEquals(13.0, replay.getVoltage(), 0.001);
        time.incrementAndGet();
        assertThrows(IllegalStateException.class, replay::getVoltage);
    }
}
