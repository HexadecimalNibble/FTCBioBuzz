package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.codeblooded.ftcodesim.input.Keys;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.codeblooded.ftcodesim.simulator.OpModeRegister;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.firstinspires.ftc.teamcode.RobotData;
import org.firstinspires.ftc.teamcode.opmodes.Auto;
import org.firstinspires.ftc.teamcode.opmodes.RobotAuto;
import org.firstinspires.ftc.teamcode.opmodes.Teleop;
import org.firstinspires.ftc.teamcode.pathing.RustPaths;
import org.firstinspires.ftc.teamcode.robot.HivePosition;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.ftcbiobuzz.pedro.PedroNativeLibrary;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;
import static org.mockito.ArgumentMatchers.doubleThat;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.doThrow;

public final class Simulate {
    private SimBiobuzzHardware hardware;
    private SimNextOpMode mode;
    private boolean previousMovingShots;
    private double previousProjectileSpeed;
    private double previousProjectileReferenceRpm;

    @Before
    public void resetRobotState() {
        previousMovingShots = Shooter.shootOnMoveEnabled;
        previousProjectileSpeed = Shooter.projectileHorizontalSpeedInPerSec;
        previousProjectileReferenceRpm = Shooter.projectileReferenceFlywheelRpm;
        RobotData.INSTANCE.setAllianceColor(null);
        RobotData.INSTANCE.setAuto(null);
    }

    @After
    public void stopSimulation() {
        try {
            if (mode != null) mode.stop();
        } finally {
            Shooter.shootOnMoveEnabled = previousMovingShots;
            Shooter.projectileHorizontalSpeedInPerSec = previousProjectileSpeed;
            Shooter.projectileReferenceFlywheelRpm = previousProjectileReferenceRpm;
        }
    }

    @Test
    public void driverStation() throws Exception {
        assumeTrue("Enable with -PinteractiveSim", Boolean.getBoolean("biobuzz.interactiveSim"));
        if (Boolean.getBoolean("biobuzz.requireRustProjection")) requireNativeProjection();
        String previousClasspath = useTestClasspath();
        try {
            SimConfig config = new SimConfig();
            SimBiobuzzHardware simHardware = new SimBiobuzzHardware();
            simHardware.configureFieldBalls(System.getProperty("biobuzz.simFieldBalls", ""));
            SimBallisticShot shot = SimBallisticShot.parse(System.getProperty("biobuzz.simBallisticShot", ""));
            simHardware.configureBallisticShots(shot);
            if (Boolean.getBoolean("biobuzz.simMovingShot")) enableMovingShotScenario(shot);
            config.simHardwareMap = simHardware;
            config.gamepad1Keybinds = new SimNextOpMode.Keyboard();
            config.field = SeasonField.BIOBUZZ;
            config.autoConfigureAscope = Boolean.getBoolean("biobuzz.simAutoScope");
            new FTCodeSim(config).run();
        } finally {
            System.setProperty("java.class.path", previousClasspath);
        }
    }

    @Test public void selectedNativeProjectionActuallyLoads() {
        assumeTrue(Boolean.getBoolean("biobuzz.requireRustProjection"));
        requireNativeProjection();
    }

    private static void requireNativeProjection() {
        PedroNativeLibrary.load();
        assertTrue("The requested Rust backend must not fall back to Java",
                RustPaths.usesRust(RustPaths.curve(new Pose(0, 0), new Pose(10, 10), new Pose(20, 0))));
    }

    private static void enableMovingShotScenario() {
        enableMovingShotScenario(null);
    }

    private static void enableMovingShotScenario(SimBallisticShot shot) {
        Shooter.shootOnMoveEnabled = true;
        Shooter.projectileHorizontalSpeedInPerSec = shot == null ? SimBiobuzzHardware.PROJECTILE_SPEED : shot.referenceSpeed;
        Shooter.projectileReferenceFlywheelRpm = shot == null ? SimBiobuzzHardware.REFERENCE_SHOT_RPM : shot.referenceRpm;
    }

    @Test
    public void driverStationDiscoversCompetitionModes() throws Exception {
        String previousClasspath = useTestClasspath();
        try {
            ByteArrayOutputStream names = new ByteArrayOutputStream();
            new OpModeRegister().writeOpmodes(new DataOutputStream(names));
            String entries = names.toString(StandardCharsets.ISO_8859_1.name());
            assertTrue(entries.contains("Biobuzz Auto"));
            assertTrue(entries.contains("Biobuzz Teleop"));
            assertFalse(entries.contains("Pedro Park Benchmark"));
        } finally {
            System.setProperty("java.class.path", previousClasspath);
        }
    }

    @Test(timeout = 35000)
    public void hiveUpAndTeleopHandoff() throws Exception {
        runAuto(RobotAuto.HiveUp, true);
        // The robot can roll or be nudged after Auto stops and before Teleop INIT.
        MotionVector parked = hardware.drive.getPosition();
        hardware.drive.setPosition(new MotionVector(parked.x - 3, parked.y + 2, parked.theta + 0.15));
        int calibrationCount = hardware.pinpoint.imuCalibrationCount;
        assertTrue("Auto INIT should still request IMU calibration", calibrationCount > 0);
        startMode(new SimNextOpMode.TeleopMode());
        mode.init_loop();
        mode.start();
        Teleop teleop = (Teleop) mode.mode;
        mode.loop();
        MotionVector physicalAtHandoff = hardware.drive.getPosition();
        Pose handoff = teleop.getFollower().pose();
        assertEquals("Teleop must keep movement tracked after Auto",
                physicalAtHandoff.x, handoff.x(), 0.01);
        assertEquals(physicalAtHandoff.y, handoff.y(), 0.01);
        assertEquals(0, Math.IEEEremainder(handoff.heading() - physicalAtHandoff.theta,
                2 * Math.PI), 0.01);
        assertEquals("Teleop must not recalibrate while the robot may be moving",
                calibrationCount, hardware.pinpoint.imuCalibrationCount);
    }

    @Test(timeout = 35000)
    public void hiveUpRed() throws Exception {
        runAuto(RobotAuto.HiveUp, false);
    }

    @Test(timeout = 10000)
    public void teleopStartClosesABlockerLeftOpenByThePreviousOpMode() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        gate.setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        double travelTime = Double.parseDouble(System.getProperty("biobuzz.simBlockerTravelSeconds", "0.08"));
        hardware.advancePhysics(travelTime + 0.02);
        assertEquals(Shooter.BLOCKER_RETRACTED_POSITION, hardware.physicalBlocker, 1e-9);

        mode.stop();
        hardware.reset();
        startMode(new SimNextOpMode.TeleopMode());
        assertFalse(gate.isPwmEnabled());
        assertEquals(Shooter.BLOCKER_RETRACTED_POSITION, hardware.physicalBlocker, 1e-9);

        mode.start();
        assertTrue("Teleop must re-enable PWM with a close command", gate.isPwmEnabled());
        hardware.advancePhysics(travelTime + 0.02);
        assertEquals(Shooter.BLOCKER_ENGAGED_POSITION, hardware.physicalBlocker, 1e-9);
    }

    @Test(timeout = 10000)
    public void nextTeleopStartsFromThePoseAfterDisabledCoast() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        runUntil(() -> hardware.drive.getVelocity().magnitude() > 20 && hardware.flywheel.getRPM() > 1000, 2500);

        mode.stop();
        hardware.reset();
        MotionVector atStop = hardware.drive.getPosition();
        int calibrationCount = hardware.pinpoint.imuCalibrationCount;
        Thread.sleep(250);

        startMode(new SimNextOpMode.TeleopMode());
        Teleop teleop = (Teleop) mode.mode;
        Pose atInit = teleop.getFollower().pose();
        double distanceAfterStop = Math.hypot(atInit.x() - atStop.x, atInit.y() - atStop.y);
        assertTrue("Teleop should see the disabled motion, measured " + distanceAfterStop + " inches",
                distanceAfterStop > 0.5);
        assertEquals(calibrationCount, hardware.pinpoint.imuCalibrationCount);
        assertTrue("The flywheel should still be spinning at INIT", hardware.flywheel.getRPM() > 0);
        assertOutputsNeutral();
    }

    @Test(timeout = 35000)
    public void hiveDownBothAlliances() throws Exception {
        runAuto(RobotAuto.HiveDown, false);
        runAuto(RobotAuto.HiveDown, true);
    }

    @Test(timeout = 15000)
    public void teleopFiresWhileDrivingWithVelocityCompensation() throws Exception {
        verifyMovingShot(false);
    }

    @Test(timeout = 15000)
    public void blueTeleopMovingShotReachesItsSelectedCell() throws Exception {
        verifyMovingShot(true);
    }

    @Test(timeout = 15000)
    public void teleopCaptureSavesMovingShotSamplesAfterStop() throws Exception {
        Set<Path> before = movingShotTraceFiles();
        enableMovingShotScenario();
        startMode(new SimNextOpMode.TeleopMode());
        mode.gamepad2.triangle = true;
        mode.init_loop();
        mode.gamepad2.triangle = false;
        mode.init_loop();
        mode.start();

        mode.gamepad2.triangle = true;
        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> hardware.flywheel.getRPM() > 1400 && hardware.drive.getVelocity().magnitude() > 5, 2500);
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        tick();
        tick();
        tick();
        assertTrue(hardware.transfer.getPower() > 0);
        hardware.overrideFlywheelEncoder(Double.NaN);
        tick();
        tick();
        assertEquals("Capture must buffer the samples until STOP", before, movingShotTraceFiles());

        mode.stop();
        assertOutputsNeutral();
        Set<Path> saved = movingShotTraceFiles();
        saved.removeAll(before);
        assertEquals("STOP should save exactly one moving-shot CSV", 1, saved.size());
        Path trace = saved.iterator().next();
        try {
            List<String> lines = Files.readAllLines(trace, StandardCharsets.UTF_8);
            List<String> header = Arrays.asList(lines.get(0).split(","));
            int velocity = header.indexOf("field_vy_inches_per_second");
            int bearing = header.indexOf("turret_bearing_degrees");
            int rpm = header.indexOf("flywheel_rpm");
            int feeding = header.indexOf("feed_command_active");
            assertTrue(velocity >= 0 && bearing >= 0 && rpm >= 0 && feeding >= 0);
            boolean movingFeed = false;
            boolean missingRpmAfterFeed = false;
            double lastTime = -1;
            for (String line : lines.subList(1, lines.size())) {
                String[] sample = line.split(",", -1);
                double time = Double.parseDouble(sample[0]);
                assertTrue("Sample times should increase", time > lastTime);
                lastTime = time;
                if (sample[rpm].isEmpty() && movingFeed) {
                    missingRpmAfterFeed = true;
                } else if (!sample[rpm].isEmpty() && sample[feeding].equals("1")
                        && Math.abs(Double.parseDouble(sample[velocity])) > 5) {
                    movingFeed |= Double.parseDouble(sample[rpm]) > 0 && Double.isFinite(Double.parseDouble(sample[bearing]));
                }
            }
            assertTrue("Capture must include coherent motion, bearing, and RPM during feed", movingFeed);
            assertTrue("Feedback lost during the shot should be captured as unavailable", missingRpmAfterFeed);
        } finally {
            Files.delete(trace);
        }
    }

    private static Set<Path> movingShotTraceFiles() throws IOException {
        Path directory = Paths.get("build", "sim-calibration");
        if (!Files.isDirectory(directory)) return new HashSet<>();
        try (Stream<Path> files = Files.list(directory)) {
            return files.filter(file -> file.getFileName().toString().startsWith("MovingShot_")).collect(Collectors.toSet());
        }
    }

    @Test public void stopAdvancesTheLastPoweredIntervalBeforeClearingOutputs() {
        AtomicLong time = new AtomicLong(1_000_000_000L);
        hardware = new SimBiobuzzHardware(13, 0, time::get);
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.robot.getShooter().getShooterMotor1().setThrottle(0.5);
        hardware.advancePhysics(2);
        mode.gamepad1.left_stick_y = -0.5f;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue(hardware.transfer.getPower() > 0);
        assertTrue(Math.abs(driveMotorPower("LFMotor")) > 0);
        assertEquals(0, hardware.movingShots);

        time.addAndGet(500_000_000L);
        mode.stop();

        assertTrue("A ball should leave before STOP is processed by the OpMode", hardware.movingShots > 0);
        assertOutputsNeutral();
    }

    private void verifyMovingShot(boolean blue) throws Exception {
        enableMovingShotScenario();
        if (blue) {
            hardware = new SimBiobuzzHardware();
            hardware.drive.setPosition(new MotionVector(107.5, 106.5, Math.PI));
            hardware.pinpoint.update();
        }
        startMode(new SimNextOpMode.TeleopMode());
        Gamepad alliance = new Gamepad();
        alliance.left_bumper = blue;
        alliance.right_bumper = !blue;
        press(alliance);
        mode.start();
        SimNextOpMode.Keyboard keyboard = new SimNextOpMode.Keyboard();
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.singleton(Keys.R)));
        tick();
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.emptySet()));
        Shooter shooter = mode.robot.getShooter();
        HivePosition expectedCell = blue ? HivePosition.BlueNonAudience : HivePosition.RedAudience;
        assertEquals(expectedCell, shooter.getHivePosition());
        runUntil(() -> hardware.flywheel.getRPM() > 1400 && Math.abs(hardware.turretAngle
                - shooter.getTargetTurretAngle().getBaseUnitMagnitude()) < Math.toRadians(3), 3500);

        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> Math.hypot(hardware.drive.getVelocity().x, hardware.drive.getVelocity().y) > 5, 2500);
        double compensated = shooter.getTargetTurretAngle().getBaseUnitMagnitude();
        Shooter.shootOnMoveEnabled = false;
        shooter.autoAlign(((Teleop) mode.mode).getFollower().pose());
        double direct = shooter.getTargetTurretAngle().getBaseUnitMagnitude();
        Shooter.shootOnMoveEnabled = true;
        assertTrue("Aim should lead by more than 1 degree", Math.abs(compensated - direct) > Math.toRadians(1));

        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.singleton(Keys.F)));
        mode.gamepad1.left_stick_x = -0.22f;
        tick();
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.emptySet()));
        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> hardware.movingShots >= 2, 2500);
        runUntil(() -> hardware.movingHitsAt(expectedCell) > 0, 1500);
    }

    @Test public void turretTrackingStaysContinuousAcrossTheAnalogWrapInBothDirections() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        hardware.turretAngle = Math.PI - 0.02;
        shooter.resetTurretAngle();
        for (int sample = 0; sample < 3; sample++) shooter.updateTurretAngle();
        assertEquals(0, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0);

        hardware.turretAngle = Math.PI + 0.02;
        shooter.updateTurretAngle();
        assertEquals(0.04, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0.003);
        hardware.turretAngle = Math.PI - 0.02;
        shooter.updateTurretAngle();
        assertEquals(0, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0.003);
    }

    @Test public void movingShotLeadDecreasesAsMeasuredFlywheelRpmIncreases() {
        enableMovingShotScenario();
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        shooter.setVelocitySupplier(() -> new Velocity(0, 25, 0));
        Pose pose = new Pose(30, 54, 0);
        hardware.flywheel.setPower(0.4);
        hardware.advancePhysics(1.2);
        shooter.autoAlign(pose);
        double lowSpeedLead = shooter.getTargetTurretAngle().getBaseUnitMagnitude();

        hardware.flywheel.setPower(0.65);
        hardware.advancePhysics(1.2);
        shooter.autoAlign(pose);
        double highSpeedLead = shooter.getTargetTurretAngle().getBaseUnitMagnitude();
        assertTrue("A faster ball should need less lead during the same strafe",
                lowSpeedLead - highSpeedLead > Math.toRadians(2));
        shooter.setVelocitySupplier(() -> new Velocity(0, 0, 4));
        shooter.autoAlign(pose);
        assertTrue("A turn moves the turret pivot even when the chassis center is stationary",
                shooter.getTargetTurretAngle().getBaseUnitMagnitude() < -0.01);
    }

    @Test(timeout = 10000)
    public void reselectingAutonomousReplacesPreparedRoute() {
        startMode(new SimNextOpMode.AutonomousMode());
        selectAuto(RobotAuto.HiveUp, true);
        Gamepad reset = new Gamepad();
        reset.start = true; // SDK alias for options.
        press(reset);
        selectAuto(RobotAuto.HiveDown, false);

        Auto autonomous = (Auto) mode.mode;
        assertEquals(RobotAuto.HiveDown, RobotData.INSTANCE.getAuto());
        assertEquals(30.0, autonomous.getFollower().pose().x(), 0.01);
        assertEquals(133.0, autonomous.getFollower().pose().y(), 0.01);
    }

    @Test(timeout = 10000)
    public void stoppingTeleopZerosOutputsWithoutSimulatorReset() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        mode.stop();
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 10000)
    public void failedMotorWritesDuringStopDoNotLeaveOtherMechanismsPowered() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        CRServo right = hardware.get(CRServo.class, "RTurretServo");
        mode.gamepad2.right_trigger = 0.6f;
        mode.loop();
        assertTrue("The test needs powered turret servos", left.getPower() > 0 && right.getPower() > 0);
        assertTrue("The test needs an active transfer", hardware.transfer.getPower() > 0);
        rejectMotorStop("ShooterMotor1");
        rejectMotorStop("IntakeMotor");

        IllegalStateException failure = assertThrows(IllegalStateException.class, mode::stop);
        assertEquals(0.0, hardware.transfer.getPower(), 0.0);
        assertEquals(0.24, hardware.blockerCommand(), 0.0);
        assertEquals(0.0, left.getPower(), 0.0);
        assertEquals(0.0, right.getPower(), 0.0);
        assertDriveNeutral();
        assertTrue("The rejected flywheel and intake writes must remain observable",
                hardware.flywheel.getPower() > 0 && hardware.intake.getPower() > 0);
        assertEquals("ShooterMotor1 stop failed", failure.getMessage());
        assertEquals(1, failure.getSuppressed().length);
        assertEquals("IntakeMotor stop failed", failure.getSuppressed()[0].getMessage());
        mode = null;
    }

    @Test(timeout = 10000)
    public void failedDriveStopWriteDoesNotLeaveTheOtherWheelsPowered() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        for (String name : new String[] {"LFMotor", "RFMotor", "LBMotor", "RBMotor"}) {
            assertTrue(name + " needs to be powered for this test", Math.abs(driveMotorPower(name)) > 0);
        }
        rejectMotorStop("LFMotor");
        IllegalStateException failure = assertThrows(IllegalStateException.class, mode::stop);
        for (String name : new String[] {"RFMotor", "LBMotor", "RBMotor"}) {
            assertEquals(name, 0.0, driveMotorPower(name), 0.0);
        }
        assertTrue("The rejected wheel write must remain observable", Math.abs(driveMotorPower("LFMotor")) > 0);
        assertFeedStopped();
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals("LFMotor stop failed", failure.getMessage());
        mode = null;
    }

    private void rejectMotorStop(String name) {
        DcMotorEx motor = hardware.get(DcMotorEx.class, name);
        DcMotorControllerEx controller = (DcMotorControllerEx) motor.getController();
        doThrow(new IllegalStateException(name + " stop failed")).when(controller)
                .setMotorPower(eq(motor.getPortNumber()), doubleThat(power -> power == 0));
    }

    @Test(timeout = 10000)
    public void pinpointReadFailureWhileDrivingAndFeedingStopsTeleopOutputs() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        hardware.pinpoint.failReads();
        IllegalStateException failure = assertThrows(IllegalStateException.class, mode::loop);
        assertEquals("Simulated Pinpoint read failure", failure.getMessage());
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 10000)
    public void sdkBadReadStopsTeleopDriveAndAllowsRecovery() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();
        Teleop teleop = (Teleop) mode.mode;
        Pose beforeFault = teleop.getFollower().pose();
        hardware.pinpoint.rejectReads(true);
        mode.loop();
        assertDriveNeutral();
        assertTrue("A manual shot can continue during a single rejected read", hardware.intake.getPower() > 0);
        assertEquals(beforeFault.x(), teleop.getFollower().pose().x(), 1e-9);
        assertEquals(0, teleop.getFollower().velocity().vx, 1e-9);

        hardware.pinpoint.rejectReads(false);
        mode.loop();
        assertTrue("Drive should resume from a new good reading", Math.abs(driveMotorPower("LFMotor")) > 0);
    }

    @Test(timeout = 10000)
    public void imuCalibrationPausesTeleopBeyondBadReadTimeoutAndRecovers() throws Exception {
        AtomicLong time = new AtomicLong();
        hardware = new SimBiobuzzHardware(13, 0, time::get);
        enableMovingShotScenario();
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.gamepad2.triangle = true;
        mode.gamepad1.left_stick_y = -0.5f;
        runUntil(() -> Math.abs(driveMotorPower("LFMotor")) > 0, 1500);

        hardware.pinpoint.recalibrateIMU();
        mode.gamepad2.cross = true;
        mode.loop();
        assertDriveNeutral();
        assertFeedStopped();

        Thread.sleep(125);
        time.set(249_000_000L);
        mode.loop();
        assertDriveNeutral();
        assertFeedStopped();

        time.set(250_000_000L);
        mode.loop();
        assertTrue("Drive should resume on the first ready sample", Math.abs(driveMotorPower("LFMotor")) > 0);
        assertFeedStopped();
    }

    @Test(timeout = 10000)
    public void stuckCalibrationAbortsTeleopWithAllMotorCommandsCleared() throws Exception {
        AtomicLong time = new AtomicLong();
        hardware = new SimBiobuzzHardware(13, 0, time::get);
        startMode(new SimNextOpMode.TeleopMode());
        runTeleopWithDriveAndShooterActive();

        hardware.pinpoint.recalibrateIMU();
        mode.loop();
        assertDriveNeutral();
        Thread.sleep(510);

        IllegalStateException failure = assertThrows(IllegalStateException.class, mode::loop);
        assertTrue(failure.getMessage().contains("500 ms: CALIBRATING"));
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 10000)
    public void autoAimedShotRequiresAnotherPressAfterRejectedPose() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        hardware.pinpoint.rejectReads(true);
        mode.gamepad2.triangle = true;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue(mode.robot.getShooter().getAutoAlign());
        assertFeedStopped();

        hardware.pinpoint.rejectReads(false);
        mode.gamepad2.triangle = false;
        mode.loop();
        assertFeedStopped();
        mode.gamepad2.cross = false;
        mode.loop();
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("A new press with fresh pose should feed", hardware.intake.getPower() > 0);
    }

    @Test(timeout = 10000)
    public void rejectedPoseCancelsAnActiveMovingShotAndRetainsTheAimTarget() throws Exception {
        enableMovingShotScenario();
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        mode.gamepad2.triangle = true;
        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> Math.hypot(hardware.drive.getVelocity().x, hardware.drive.getVelocity().y) > 5, 1800);
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("The test needs an active shot", hardware.intake.getPower() > 0);
        double target = shooter.getTargetTurretAngle().getBaseUnitMagnitude();

        hardware.pinpoint.rejectReads(true);
        mode.loop();
        assertFeedStopped();
        assertEquals(target, shooter.getTargetTurretAngle().getBaseUnitMagnitude(), 1e-9);
    }

    @Test(timeout = 10000)
    public void movingShotCancelsOnLostFlywheelFeedbackAndRequiresAFreshPress() throws Exception {
        enableMovingShotScenario();
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.gamepad2.triangle = true;
        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> hardware.flywheel.getRPM() > 1400 && hardware.drive.getVelocity().magnitude() > 5, 2500);
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("The test needs an active shot", hardware.intake.getPower() > 0);

        hardware.overrideFlywheelEncoder(0.0);
        mode.loop();
        assertFeedStopped();

        hardware.overrideFlywheelEncoder(Double.NaN);
        mode.loop();
        assertFeedStopped();
        assertEquals(0, hardware.flywheel.getPower(), 0);

        hardware.overrideFlywheelEncoder(null);
        mode.loop();
        assertFeedStopped();
        mode.gamepad2.cross = false;
        mode.loop();
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("A fresh press with usable flywheel feedback should feed", hardware.intake.getPower() > 0);
    }

    @Test public void movingShotRequiresAReachableInterceptWithFixedSpeed() {
        enableMovingShotScenario();
        Shooter.projectileReferenceFlywheelRpm = 0;
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.gamepad2.triangle = true;
        mode.loop();
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("Fixed-speed lead can compute an intercept without waiting for measured RPM",
                hardware.intake.getPower() > 0);

        // Moving straight away faster than the calibrated projectile can travel leaves no positive intercept.
        mode.robot.getShooter().setVelocitySupplier(() -> new Velocity(-1000, 0, 0));
        mode.loop();
        assertFeedStopped();
    }

    @Test(timeout = 10000)
    public void invalidTurretFeedbackStopsAutomaticFeedAndRequiresANewShootPress() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        CRServo right = hardware.get(CRServo.class, "RTurretServo");
        mode.gamepad2.triangle = true;
        runUntil(() -> Math.abs(left.getPower()) > 0.05, 1500);
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue(hardware.intake.getPower() > 0);
        double lastGoodAngle = shooter.getTotalTurretAngle().getBaseUnitMagnitude();

        hardware.overrideTurretEncoder(3.3);
        mode.loop();
        assertFeedStopped();
        assertEquals(0, left.getPower(), 0);
        assertEquals(0, right.getPower(), 0);
        assertEquals(lastGoodAngle, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0);

        hardware.overrideTurretEncoder(null);
        mode.loop();
        assertFeedStopped();
        mode.gamepad2.cross = false;
        mode.loop();
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("A fresh press after the encoder recovers should feed", hardware.intake.getPower() > 0);
    }

    @Test public void nonfiniteTurretSamplesDoNotOverwriteTheAngleReference() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        shooter.updateTurretAngle();
        hardware.overrideTurretEncoder(Double.NaN);
        shooter.updateTurretAngle();
        assertEquals(0, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0);
        hardware.overrideTurretEncoder(null);
        hardware.turretAngle += 0.03;
        shooter.updateTurretAngle();
        assertEquals(0.03, shooter.getTotalTurretAngle().getBaseUnitMagnitude(), 0.003);
    }

    @Test public void unobservedManualTurretTurnRequiresZeroBeforeAutomaticShooting() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.loop();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        hardware.overrideTurretEncoder(Double.NaN);
        mode.gamepad2.right_trigger = 1;
        mode.loop();
        assertTrue("Manual control should remain available with invalid feedback", Math.abs(left.getPower()) > 0);
        hardware.advancePhysics(3);
        assertTrue("A complete turn cannot be counted from the returning voltage alone",
                Math.abs(hardware.turretAngle) > 2 * Math.PI);
        mode.gamepad2.right_trigger = 0;
        mode.loop();
        hardware.overrideTurretEncoder(null);
        mode.gamepad2.triangle = true;
        mode.loop();
        mode.gamepad2.triangle = false;
        mode.gamepad2.cross = true;
        mode.loop();
        assertFeedStopped();
        assertEquals(0, left.getPower(), 0);

        // Place the turret at its known physical zero before using the driver shortcut.
        hardware.turretAngle = Math.rint(hardware.turretAngle / (2 * Math.PI)) * (2 * Math.PI);
        mode.gamepad2.cross = false;
        mode.gamepad2.back = true;
        mode.gamepad2.share = true;
        mode.gamepad2.right_trigger = 0.5f;
        mode.loop();
        for (int sample = 0; sample < 2; sample++) {
            mode.loop();
            assertEquals("The zero shortcut must not command manual power", 0, left.getPower(), 0);
        }
        mode.gamepad2.back = false;
        mode.gamepad2.share = false;
        mode.gamepad2.right_trigger = 0;
        mode.loop();
        mode.gamepad2.cross = true;
        mode.loop();
        assertTrue("Automatic feeding should recover after the operator zeroes the turret", hardware.intake.getPower() > 0);
    }

    @Test public void turretFeedbackFaultOnManualTriggerReleaseLosesTheReference() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.loop();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        mode.gamepad2.right_trigger = 1;
        mode.loop();
        assertTrue(Math.abs(left.getPower()) > 0);
        hardware.advancePhysics(0.1);
        mode.gamepad2.right_trigger = 0;
        hardware.overrideTurretEncoder(Double.NaN);
        mode.loop();

        hardware.overrideTurretEncoder(null);
        mode.gamepad2.ps = true;
        mode.gamepad2.right_trigger = 0.5f;
        mode.loop();
        mode.loop();
        assertEquals("Automatic positioning needs an established reference", 0, left.getPower(), 0);
    }

    @Test public void rejectedTurretSampleRestartsTheZeroingWindow() {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Shooter shooter = mode.robot.getShooter();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        shooter.resetTurretAngle();
        mode.gamepad2.ps = true;
        mode.gamepad2.right_trigger = 0.5f;
        mode.loop(); // Requests a 90 degree setpoint after the first calibration reading.
        mode.loop();
        hardware.overrideTurretEncoder(Double.NaN);
        mode.loop();
        assertEquals(0, left.getPower(), 0);

        hardware.overrideTurretEncoder(null);
        mode.loop();
        mode.loop();
        assertEquals(0, left.getPower(), 0);
        mode.loop();
        assertTrue("Three new good readings should restore positioning", Math.abs(left.getPower()) > 0.05);
    }

    private void assertFeedStopped() {
        assertEquals(0.0, hardware.intake.getPower(), 0.0);
        assertEquals(0.0, hardware.transfer.getPower(), 0.0);
        assertEquals(0.24, hardware.blockerCommand(), 0.0);
    }

    private void runTeleopWithDriveAndShooterActive() throws Exception {
        mode.start();
        mode.gamepad1.left_stick_y = -0.5f;
        mode.gamepad2.dpad_up = true; // Manual flywheel setpoint.
        mode.gamepad2.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.flywheel.getPower() > 0
                && Math.abs(driveMotorPower("LFMotor")) > 0, 1500);
    }

    private void assertOutputsNeutral() {
        assertFeedStopped();
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertDriveNeutral();
    }

    private void assertDriveNeutral() {
        for (String motor : new String[] {"LFMotor", "RFMotor", "LBMotor", "RBMotor"}) {
            assertEquals(motor, 0.0, driveMotorPower(motor), 0.0);
        }
    }

    private double driveMotorPower(String motor) {
        return hardware.get(com.qualcomm.robotcore.hardware.DcMotorEx.class, motor).getPower();
    }

    @Test(timeout = 10000)
    public void canceledShotCanBeRestartedImmediately() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.gamepad2.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0, 500);
        mode.gamepad2.cross = false;
        mode.gamepad2.square = true;
        tick();
        assertEquals(0.0, hardware.intake.getPower(), 0.0);
        assertEquals(0.24, hardware.blockerCommand(), 0.0);

        mode.gamepad2.square = false;
        mode.gamepad2.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0, 350);
        assertEquals(0.43, hardware.blockerCommand(), 0.0);
    }

    @Test(timeout = 10000)
    public void cachedControllerFrameCannotKeepDrivingAfterPacketsStop() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        Gamepad controller = new Gamepad();
        controller.setTimestamp(1000);
        controller.left_stick_y = -0.5f;
        byte[] cached = controller.toByteArray();
        mode.gamepad1.fromByteArray(cached);
        mode.loop();
        assertTrue(Math.abs(driveMotorPower("LFMotor")) > 0);

        Thread.sleep(175);
        // FTCodeSim deserializes its last packet every loop, even after disconnection.
        mode.gamepad1.fromByteArray(cached);
        mode.loop();
        assertDriveNeutral();
        mode.gamepad1.fromByteArray(cached);
        mode.loop();
        assertDriveNeutral();

        controller.setTimestamp(1001);
        mode.gamepad1.fromByteArray(controller.toByteArray());
        mode.loop();
        assertTrue(Math.abs(driveMotorPower("LFMotor")) > 0);

        byte[] keyboard = new SimNextOpMode.Keyboard().getByteArray(Collections.singleton(Keys.W));
        mode.gamepad1.fromByteArray(keyboard);
        mode.loop();
        Thread.sleep(175);
        mode.gamepad1.fromByteArray(keyboard);
        mode.loop();
        assertTrue("A held keyboard key should still be active", Math.abs(driveMotorPower("LFMotor")) > 0);
    }

    @Test(timeout = 10000)
    public void teleopCanDriveToAndCollectAnEjectedBall() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        mode.gamepad1.share = true;
        mode.gamepad1.cross = true;
        runUntil(() -> hardware.ballsLoaded() == 2, 1500);

        mode.gamepad1.share = false;
        mode.gamepad1.cross = false;
        mode.gamepad1.square = true;
        tick();
        assertFeedStopped();

        mode.gamepad1.square = false;
        mode.gamepad1.cross = true;
        runUntil(() -> hardware.intake.getRPM() > 300 && hardware.transfer.getRPM() > 300, 1500);
        assertEquals(2, hardware.ballsLoaded());

        mode.gamepad1.left_stick_y = -0.35f;
        runUntil(() -> hardware.ballsLoaded() == 3, 2500);
    }

    @Test(timeout = 10000)
    public void stalledTransferStopsIntakeAndAllowsANewRequestAfterClearing() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        hardware.transfer.setLoad(30);
        mode.gamepad1.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.transfer.isOverCurrent(), 1200);
        assertEquals("The simulated jam must prevent the transfer from turning", 0, hardware.transfer.getRPM(), 0);
        runUntil(() -> hardware.transfer.getPower() == 0.0, 600);
        assertFeedStopped();

        hardware.transfer.setLoad(1);
        mode.gamepad1.cross = false;
        tick();
        mode.gamepad1.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.transfer.getPower() > 0, 500);
    }

    @Test(timeout = 10000)
    public void stalledTransferStopsShootingAndClosesBlocker() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        mode.start();
        hardware.transfer.setLoad(30);
        mode.gamepad2.cross = true;
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.transfer.isOverCurrent(), 1200);
        assertEquals(0.43, hardware.blockerCommand(), 0.0);
        runUntil(() -> hardware.transfer.getPower() == 0.0, 600);
        assertFeedStopped();
    }

    @Test(timeout = 15000)
    public void autoStopDuringFeedingLeavesOutputsNeutral() throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
        selectAuto(RobotAuto.HiveUp, false);
        mode.start();
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.flywheel.getPower() > 0, 5000);
        mode.stop();
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 15000)
    public void pinpointReadFailureDuringAutoFeedLeavesOutputsNeutral() throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
        selectAuto(RobotAuto.HiveUp, false);
        mode.start();
        runUntil(() -> hardware.intake.getPower() > 0 && hardware.flywheel.getPower() > 0, 5000);
        hardware.pinpoint.failReads();
        IllegalStateException failure = assertThrows(IllegalStateException.class, mode::loop);
        assertEquals("Simulated Pinpoint read failure", failure.getMessage());
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 12000)
    public void persistentSdkBadReadAbortsAutoAndClearsMechanisms() throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
        selectAuto(RobotAuto.HiveUp, false);
        mode.start();
        runUntil(() -> hardware.flywheel.getPower() > 0 && Math.abs(driveMotorPower("LFMotor")) > 0, 6500);
        hardware.pinpoint.rejectReads(true);
        mode.loop();
        assertDriveNeutral();
        IllegalStateException failure = assertThrows(IllegalStateException.class, () -> {
            for (int i = 0; i < 30; i++) tick();
        });
        assertTrue(failure.getMessage(), failure.getMessage().contains("FAULT_BAD_READ"));
        assertOutputsNeutral();
        mode = null;
    }

    @Test(timeout = 10000)
    public void autoStartWithoutSelectionDoesNotActuate() throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
        mode.start();
        tick();
        assertEquals(0.0, hardware.intake.getPower(), 0.0);
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals(0.0, hardware.drive.getVelocity().magnitude(), 0.0);
    }

    private void runAuto(RobotAuto auto, boolean blue) throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
        selectAuto(auto, blue);
        if (auto == RobotAuto.HiveUp) {
            hardware.configureFieldBalls(blue ? "137,134.75" : "4.5,6.75");
        }
        assertEquals(auto, RobotData.INSTANCE.getAuto());
        MotionVector start = hardware.drive.getPosition();
        Auto autonomous = (Auto) mode.mode;
        mode.start();
        runUntil(() -> {
            MotionVector pose = hardware.drive.getPosition();
            return hardware.shots >= 3 && Math.hypot(pose.x - start.x, pose.y - start.y) > 10;
        }, 16000);
        try {
            runUntil(() -> !Scheduler.isScheduled(autonomous.getAutoCommand()), 12000);
        } catch (AssertionError e) {
            throw new AssertionError(autonomous.getFollower().debug().toString(), e);
        }
        Pose parked = autonomous.getFollower().pose();
        if (auto == RobotAuto.HiveUp) {
            assertEquals("HiveUp should collect the test ball on its garden route", 1, hardware.ballsLoaded());
        }
        double redTargetX = auto == RobotAuto.HiveUp ? 13.0 : 10.0;
        double redTargetY = auto == RobotAuto.HiveUp ? 96.0 : 95.0;
        double targetX = blue ? 141.5 - redTargetX : redTargetX;
        double targetY = blue ? 141.5 - redTargetY : redTargetY;
        // HiveUp exits along the curve tangent from (35, 50) to (13, 96).
        double redHeading = auto == RobotAuto.HiveUp ? Math.atan2(46, -22) : -Math.PI / 2;
        double targetHeading = blue ? redHeading + Math.PI : redHeading;
        String scenario = auto + (blue ? " blue" : " red");
        assertParked(scenario + " Pinpoint", targetX, targetY, targetHeading, parked.x(), parked.y(), parked.heading());
        MotionVector chassis = hardware.drive.getPosition();
        assertParked(scenario + " chassis", targetX, targetY, targetHeading, chassis.x, chassis.y, chassis.theta);
        mode.stop();
        hardware.reset();
        mode = null;
        hardware.advancePhysics(10.0);
        MotionVector settled = hardware.drive.getPosition();
        MotionVector velocity = hardware.drive.getVelocity();
        assertEquals(scenario + " chassis should come to rest", 0.0, velocity.magnitude(), 1e-6);
        assertEquals(scenario + " chassis should stop turning", 0.0, velocity.theta, 1e-6);
        assertParked(scenario + " settled chassis", targetX, targetY, targetHeading, settled.x, settled.y, settled.theta);
    }

    private static void assertParked(String scenario, double targetX, double targetY, double targetHeading,
                                     double x, double y, double heading) {
        double positionError = Math.hypot(x - targetX, y - targetY);
        double headingError = Math.toDegrees(Math.abs(Math.IEEEremainder(heading - targetHeading, 2 * Math.PI)));
        assertTrue(scenario + " parking error was " + positionError + " inches", positionError < 4);
        assertTrue(scenario + " parking heading error was " + headingError + " degrees", headingError < 12);
    }

    private void selectAuto(RobotAuto auto, boolean blue) {
        Gamepad selection = new Gamepad();
        selection.left_bumper = blue;
        selection.right_bumper = !blue;
        press(selection);
        if (auto == RobotAuto.HiveDown) {
            Gamepad down = new Gamepad();
            down.dpad_down = true;
            press(down);
        }
        Gamepad confirm = new Gamepad();
        confirm.a = true;
        press(confirm);
        mode.init_loop();
    }

    private void startMode(SimNextOpMode next) {
        if (hardware == null) hardware = new SimBiobuzzHardware();
        mode = next;
        mode.hardwareMap = hardware;
        mode.telemetry = new SimTelemetry();
        mode.gamepad1 = new Gamepad();
        mode.gamepad2 = new Gamepad();
        mode.init();
        hardware.update();
    }

    private void press(Gamepad pressed) {
        mode.gamepad1.copy(pressed);
        mode.init_loop();
        mode.gamepad1.copy(new Gamepad());
        mode.init_loop();
    }

    private void tick() throws InterruptedException {
        mode.loop();
        Thread.sleep(10);
        hardware.update();
    }

    private void runUntil(BooleanSupplier condition, long timeoutMs) throws InterruptedException {
        long deadline = System.nanoTime() + timeoutMs * 1_000_000;
        while (!condition.getAsBoolean() && System.nanoTime() < deadline) tick();
        MotionVector pose = hardware.drive.getPosition();
        assertTrue(String.format("Simulation timed out after %d ms at (%.1f, %.1f, %.1f°), turret %.1f°, shots %d, hits %d",
                timeoutMs, pose.x, pose.y, Math.toDegrees(pose.theta), Math.toDegrees(hardware.turretAngle),
                hardware.shots, hardware.hits), condition.getAsBoolean());
    }

    private static String useTestClasspath() throws Exception {
        // Scan the desktop entry points. FTCodeSim drives iterative OpModes; the SDK-native
        // tuning modes require a Control Hub and won't appear in the desktop picker.
        String previous = System.getProperty("java.class.path");
        System.setProperty("java.class.path", Paths.get(SimNextOpMode.class.getProtectionDomain()
                .getCodeSource().getLocation().toURI()).toString());
        return previous;
    }
}
