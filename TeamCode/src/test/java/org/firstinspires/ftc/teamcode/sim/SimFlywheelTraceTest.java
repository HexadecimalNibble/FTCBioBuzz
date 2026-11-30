package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.robot.FlywheelCharacterization;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.junit.Test;

import java.io.IOException;
import java.io.StringWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.DoubleSupplier;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public final class SimFlywheelTraceTest {
    @Test public void recordsSpinUpAndCoastInCompetitionEncoderUnits() throws IOException {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        AtomicLong time = new AtomicLong();
        StringWriter csv = new StringWriter();
        assertTrue(FlywheelCharacterization.record(flywheelMotor(hardware), hardware::getVoltage,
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

        export("flywheel.csv", csv);
    }

    @Test public void recordsSingleBallFeedAndPoweredRecovery() throws IOException {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        stageOneBall(hardware);
        AtomicLong time = new AtomicLong();
        StringWriter csv = new StringWriter();
        FlywheelCharacterization.LoadedFeed feed = loadedFeed(hardware, time);
        assertTrue(FlywheelCharacterization.record(flywheelMotor(hardware), hardware::getVoltage, time::get,
                () -> true, () -> advance(hardware, time), csv, feed));

        assertEquals(1, hardware.shots);
        assertEquals(0, hardware.ballsLoaded());
        assertTrue(csv.toString().contains(",Flywheel,feeding,1.000000000,0.500,1.000,"));
        assertTrue(csv.toString().contains(",Flywheel,recovery,1.000000000,0.500,1.000,"));
        assertFeedStopped(hardware);
        export("flywheel-loaded.csv", csv);
    }

    @Test public void jamDuringLoadedCaptureStopsFeedAndFlywheel() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        hardware.transfer.setLoad(30);
        AtomicLong time = new AtomicLong();
        StringWriter csv = new StringWriter();
        FlywheelCharacterization.LoadedFeed feed = loadedFeed(hardware, time);
        assertFalse(FlywheelCharacterization.record(flywheelMotor(hardware), hardware::getVoltage, time::get,
                () -> true, () -> advance(hardware, time), csv, feed));
        assertEquals(1_750_000_000L, time.get());
        assertFalse(csv.toString().contains(",recovery,"));
        assertFeedStopped(hardware);
    }

    @Test public void stopDuringLoadedFeedClosesTheBlockerAndStopsAllMotors() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        AtomicLong time = new AtomicLong();
        FlywheelCharacterization.LoadedFeed feed = loadedFeed(hardware, time);
        assertFalse(FlywheelCharacterization.record(flywheelMotor(hardware), hardware::getVoltage, time::get,
                () -> time.get() < 1_600_000_000L, () -> {
                    if (time.get() >= 1_500_000_000L) {
                        assertEquals(Shooter.BLOCKER_RETRACTED_POSITION, hardware.blockerCommand(), 0.0);
                        assertEquals(1.0, hardware.transfer.getPower(), 0.0);
                    }
                    advance(hardware, time);
                }, new StringWriter(), feed));
        assertFeedStopped(hardware);
    }

    @Test public void stopDuringSpinUpClearsFlywheelPower() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        DcMotorEx motor = flywheelMotor(hardware);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        AtomicLong time = new AtomicLong();
        assertFalse(FlywheelCharacterization.record(motor, hardware::getVoltage, time::get,
                () -> time.get() < 100_000_000L, () -> {
                    assertEquals(FlywheelCharacterization.POWER, hardware.flywheel.getPower(), 0.0);
                    advance(hardware, time);
                }, new StringWriter()));
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals(DcMotor.RunMode.RUN_TO_POSITION, hardware.flywheel.getMode());
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, hardware.flywheel.getZeroPowerBehavior());
    }

    private static void advance(SimBiobuzzHardware hardware, AtomicLong time) {
        SimVoltageReplay.advanceSample(hardware, time, FlywheelCharacterization.SAMPLE_INTERVAL_MS);
    }

    private static void stageOneBall(SimBiobuzzHardware hardware) {
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        for (int i = 0; i < 300 && hardware.ballsLoaded() > 1; i++) {
            hardware.advancePhysics(0.01);
        }
        hardware.resetAt(1_000_000_000L);
        hardware.prepareOpModeAt(false, 11_000_000_000L);
        assertEquals("Stage one ball for the paired Control Hub procedure", 1, hardware.ballsLoaded());
    }

    private static FlywheelCharacterization.LoadedFeed loadedFeed(SimBiobuzzHardware hardware, AtomicLong time) {
        return new FlywheelCharacterization.LoadedFeed(
                hardware.get(DcMotorEx.class, "IntakeMotor"), hardware.get(DcMotorEx.class, "TransferMotor"),
                hardware.get(Servo.class, "BlockerServo"), time::get);
    }

    private static DcMotorEx flywheelMotor(SimBiobuzzHardware hardware) {
        return hardware.get(DcMotorEx.class, "ShooterMotor1");
    }

    private static void assertFeedStopped(SimBiobuzzHardware hardware) {
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals(0.0, hardware.intake.getPower(), 0.0);
        assertEquals(0.0, hardware.transfer.getPower(), 0.0);
        assertEquals(Shooter.BLOCKER_ENGAGED_POSITION, hardware.blockerCommand(), 0.0);
    }

    private static void export(String filename, StringWriter csv) throws IOException {
        if (!Boolean.getBoolean("biobuzz.exportFlywheelTrace")) return;
        AtomicLong time = new AtomicLong();
        DoubleSupplier voltage = SimVoltageReplay.sourceFor(filename, time::get);
        if (voltage != null) {
            SimBiobuzzHardware hardware = SimBiobuzzHardware.withVoltageSource(voltage);
            FlywheelCharacterization.LoadedFeed feed = null;
            if (filename.equals("flywheel-loaded.csv")) {
                stageOneBall(hardware);
                feed = loadedFeed(hardware, time);
            }
            csv = new StringWriter();
            assertTrue(FlywheelCharacterization.record(flywheelMotor(hardware), hardware::getVoltage,
                    time::get, () -> true, () -> advance(hardware, time), csv, feed));
        }
        Path output = Paths.get(System.getProperty("biobuzz.driveTraceDirectory"));
        Files.createDirectories(output);
        Files.write(output.resolve(filename), csv.toString().getBytes(StandardCharsets.UTF_8));
    }
}
