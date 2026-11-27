package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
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
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Paths;
import java.util.Collections;
import java.util.function.BooleanSupplier;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

public final class Simulate {
    private SimBiobuzzHardware hardware;
    private SimNextOpMode mode;
    private boolean previousMovingShots;
    private double previousProjectileSpeed;

    @Before
    public void enableSimulation() {
        previousMovingShots = Shooter.shootOnMoveEnabled;
        previousProjectileSpeed = Shooter.projectileHorizontalSpeedInPerSec;
        Shooter.shootOnMoveEnabled = true;
        Shooter.projectileHorizontalSpeedInPerSec = SimBiobuzzHardware.PROJECTILE_SPEED;
        RobotData.INSTANCE.setPose(null);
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
        }
    }

    @Test
    public void driverStation() throws Exception {
        assumeTrue("Enable with -PinteractiveSim", Boolean.getBoolean("biobuzz.interactiveSim"));
        String previousClasspath = useTestClasspath();
        try {
            SimConfig config = new SimConfig();
            config.simHardwareMap = new SimBiobuzzHardware();
            config.gamepad1Keybinds = new SimNextOpMode.Keyboard();
            config.field = SeasonField.BIOBUZZ;
            config.autoConfigureAscope = Boolean.getBoolean("biobuzz.simAutoScope");
            new FTCodeSim(config).run();
        } finally {
            System.setProperty("java.class.path", previousClasspath);
        }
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
        Pose lastPose = RobotData.INSTANCE.getPose();
        startMode(new SimNextOpMode.TeleopMode());
        mode.init_loop();
        mode.start();
        Teleop teleop = (Teleop) mode.mode;
        tick();
        assertEquals(lastPose.x(), teleop.getFollower().pose().x(), 0.01);
        assertEquals(lastPose.y(), teleop.getFollower().pose().y(), 0.01);
    }

    @Test(timeout = 35000)
    public void hiveUpRed() throws Exception {
        runAuto(RobotAuto.HiveUp, false);
    }

    @Test(timeout = 35000)
    public void hiveDownBothAlliances() throws Exception {
        runAuto(RobotAuto.HiveDown, false);
        runAuto(RobotAuto.HiveDown, true);
    }

    @Test(timeout = 15000)
    public void teleopFiresWhileDrivingWithVelocityCompensation() throws Exception {
        startMode(new SimNextOpMode.TeleopMode());
        Gamepad alliance = new Gamepad();
        alliance.right_bumper = true;
        press(alliance);
        mode.start();
        SimNextOpMode.Keyboard keyboard = new SimNextOpMode.Keyboard();
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.singleton(Keys.R)));
        tick();
        mode.gamepad2.triangle = false;
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.emptySet()));
        Shooter shooter = mode.robot.getShooter();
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
        mode.gamepad2.cross = false;
        mode.gamepad1.fromByteArray(keyboard.getByteArray(Collections.emptySet()));
        mode.gamepad1.left_stick_x = -0.22f;
        runUntil(() -> hardware.movingShots >= 2, 2500);
        runUntil(() -> hardware.hits > 0, 1500);
    }

    private void runAuto(RobotAuto auto, boolean blue) throws Exception {
        startMode(new SimNextOpMode.AutonomousMode());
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
        if (auto == RobotAuto.HiveUp) {
            Pose parked = autonomous.getFollower().pose();
            double targetX = blue ? 128.5 : 13.0;
            double targetY = blue ? 45.5 : 96.0;
            assertTrue("HiveUp should finish near its park target",
                    Math.hypot(parked.x() - targetX, parked.y() - targetY) < 4);
        }
        mode.stop();
        hardware.reset();
        mode = null;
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
