package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.firstinspires.ftc.teamcode.robot.HivePosition;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.junit.Test;
import org.psilynx.psikit.core.LogTable;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGDecoder;
import org.psilynx.psikit.core.rlog.RLOGEncoder;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;
import javax.xml.parsers.DocumentBuilderFactory;
import java.io.ByteArrayInputStream;
import java.io.DataInputStream;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

public final class SimBiobuzzHardwareTest {
    @Test public void matchesConfiguredCompetitionDevicesAndRejectsUnknownNames() throws Exception {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        Map<String, Class<?>> types = new HashMap<>();
        types.put("goBILDA5202SeriesMotor", DcMotorEx.class);
        types.put("DigitalDevice", DigitalChannel.class);
        types.put("goBILDAPinpoint", GoBildaPinpointDriver.class);
        types.put("AnalogInput", AnalogInput.class);
        types.put("Servo", Servo.class);
        types.put("ContinuousRotationServo", CRServo.class);
        DocumentBuilderFactory parser = DocumentBuilderFactory.newInstance();
        parser.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
        NodeList devices = parser.newDocumentBuilder().parse(Paths.get("src/main/res/xml/hardwareconfig.xml").toFile())
                .getElementsByTagName("*");
        int checked = 0;
        for (int i = 0; i < devices.getLength(); i++) {
            Element device = (Element) devices.item(i);
            Class<?> type = types.get(device.getTagName());
            if (type != null) {
                String name = device.getAttribute("name");
                assertNotNull(name, hardware.tryGet(type, name));
                if (type == DcMotorEx.class) {
                    assertEquals(name, Integer.parseInt(device.getAttribute("port")),
                            hardware.get(DcMotorEx.class, name).getPortNumber());
                }
                checked++;
            }
        }
        assertTrue("Expected competition hardware in the deployed configuration", checked >= 15);
        assertNull(hardware.tryGet(DcMotorEx.class, "ShooterMotorTypo"));
    }

    @Test public void leftWheelMountingMakesReversedDirectionObservable() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        MotionVector start = hardware.drive.getPosition();
        driveForward(hardware, Direction.REVERSE);
        hardware.advancePhysics(0.25);
        MotionVector forward = hardware.drive.getPosition();
        assertTrue(forward.x > start.x + 1.0);
        assertEquals(start.y, forward.y, 1e-6);
        assertEquals(start.theta, forward.theta, 1e-6);

        hardware.reset();
        driveForward(hardware, Direction.FORWARD);
        hardware.advancePhysics(0.5);
        assertTrue("Wrong wheel direction should rotate the chassis",
                Math.abs(hardware.drive.getPosition().theta - forward.theta) > 0.05);
    }

    @Test public void disabledWheelsOnlyApplyEffortAfterTheyAreReenabled() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        MotionVector start = hardware.drive.getPosition();
        driveForward(hardware, Direction.REVERSE);
        String[] wheelNames = {"LFMotor", "RFMotor", "LBMotor", "RBMotor"};
        for (String name : wheelNames) {
            DcMotorEx motor = hardware.get(DcMotorEx.class, name);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMotorDisable();
        }

        hardware.advancePhysics(0.25);
        assertEquals("A stored drive command must not propel a disabled wheel",
                start.x, hardware.drive.getPosition().x, 1e-6);
        for (String name : wheelNames) {
            DcMotorEx motor = hardware.get(DcMotorEx.class, name);
            assertFalse(motor.isMotorEnabled());
            assertEquals(0.5, motor.getPower(), 0);
            assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motor.getZeroPowerBehavior());
            motor.setMotorEnable();
            assertTrue(motor.isMotorEnabled());
        }
        hardware.advancePhysics(0.25);
        assertTrue(hardware.drive.getPosition().x > start.x + 1.0);
    }

    @Test public void disconnectedDriveMotorKeepsItsSdkCommandAndTransferEncoder() {
        String property = "biobuzz.simDisconnectedDriveMotors";
        String previous = System.setProperty(property, "LFMotor");
        SimBiobuzzHardware hardware;
        try {
            hardware = new SimBiobuzzHardware();
        } finally {
            if (previous == null) System.clearProperty(property);
            else System.setProperty(property, previous);
        }
        driveForward(hardware, Direction.REVERSE, 1);
        DcMotorEx leftFront = hardware.get(DcMotorEx.class, "LFMotor");
        leftFront.setMotorDisable();
        leftFront.setMotorEnable();
        leftFront.setPower(0.95);
        assertTrue(leftFront.isMotorEnabled());
        assertEquals(0.95, leftFront.getPower(), 0);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.85);
        hardware.pinpoint.update();

        double heading = hardware.drive.getPosition().theta;
        assertTrue("The chassis should turn when the left front motor has no drive effort", heading > 0.1);
        assertEquals(heading, hardware.pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS), 1e-6);
        assertTrue("The separate transfer encoder should still count", leftFront.getCurrentPosition() != 0);

        hardware.resetAt(1_000_000_000L);
        hardware.prepareOpModeAt(true, 1_000_000_000L);
        double angleAtInit = hardware.drive.getPosition().theta;
        driveForward(hardware, Direction.REVERSE, 1);
        hardware.advancePhysics(0.85);
        assertTrue("Preparing a new Auto should preserve the disconnection",
                hardware.drive.getPosition().theta - angleAtInit > 0.1);
    }

    @Test public void newPowerCommandReenablesADisabledWheelOrRoller() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        for (String name : new String[] {"LFMotor", "TransferMotor"}) {
            DcMotorEx motor = hardware.get(DcMotorEx.class, name);
            motor.setPower(0.5);
            motor.setMotorDisable();
            assertFalse(motor.isMotorEnabled());
            motor.setPower(0.5);
            assertFalse(name + " should stay disabled for a cached power command", motor.isMotorEnabled());
            motor.setPower(0.6);
            assertTrue(name + " must reenable when the hub receives a new power command", motor.isMotorEnabled());
            assertTrue(((DcMotorEx) hardware.get(name)).isMotorEnabled());
        }
    }

    @Test public void headingResetChangesOdometryWithoutMovingTheChassis() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        MotionVector start = hardware.drive.getPosition();
        hardware.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 40, 50, AngleUnit.RADIANS, Math.PI / 2));
        assertEquals(start.x, hardware.drive.getPosition().x, 1e-6);
        assertEquals(start.y, hardware.drive.getPosition().y, 1e-6);
        assertEquals(start.theta, hardware.drive.getPosition().theta, 1e-6);

        driveForward(hardware, Direction.REVERSE);
        hardware.advancePhysics(0.25);
        hardware.pinpoint.update();
        assertEquals(40, hardware.pinpoint.getPosX(DistanceUnit.INCH), 1e-6);
        assertTrue(hardware.pinpoint.getPosY(DistanceUnit.INCH) > 51);
        assertEquals(0, hardware.pinpoint.getVelX(DistanceUnit.INCH), 1e-6);
        assertTrue(hardware.pinpoint.getVelY(DistanceUnit.INCH) > 0);
    }

    @Test public void pedroPinpointDirectionAndPodTypeAffectMeasuredTravel() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        MotionVector start = hardware.drive.getPosition();
        PinpointLocalizer localizer = new PinpointLocalizer(hardware, new PinpointConfig(config -> {
            config.name.set("pinpoint");
            config.xPodOffset.set(2.703127523106853);
            config.yPodOffset.set(0.5665956707451287);
            config.globalDistanceUnit.set(DistanceUnit.INCH);
            config.offsetUnits.set(DistanceUnit.INCH);
            config.podType.set(GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            config.xPodDirection.set(EncoderDirection.FORWARD);
            config.yPodDirection.set(EncoderDirection.FORWARD);
        }));
        localizer.setPose(Pose.zero());
        driveForward(hardware, Direction.REVERSE);
        hardware.advancePhysics(0.25);
        localizer.update();
        double actualTravel = hardware.drive.getPosition().x - start.x;
        assertTrue("The chassis should drive forward", actualTravel > 1);
        assertEquals("A backwards four-bar pod configured as a swingarm reverses and scales odometry",
                -1.5 * actualTravel, localizer.pose().x(), 0.01);
        assertEquals(-1.5 * hardware.drive.getVelocity().x, localizer.twist().toVector2D().x(), 0.01);
    }

    @Test public void pinpointReportsCalibrationAndHoldsItsLastReading() {
        AtomicLong time = new AtomicLong();
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13, 0, time::get);
        MotionVector start = hardware.drive.getPosition();
        hardware.pinpoint.recalibrateIMU();
        hardware.drive.setPosition(new MotionVector(start.x + 2, start.y, start.theta));
        time.set(249_000_000L);
        hardware.pinpoint.update();

        assertEquals(DeviceStatus.CALIBRATING, hardware.pinpoint.getDeviceStatus());
        assertEquals(start.x, hardware.pinpoint.getPosX(DistanceUnit.INCH), 1e-6);
        time.set(250_000_000L);
        hardware.pinpoint.update();
        assertEquals(DeviceStatus.READY, hardware.pinpoint.getDeviceStatus());
        assertEquals(start.x + 2, hardware.pinpoint.getPosX(DistanceUnit.INCH), 1e-6);
    }

    @Test public void pinpointResetClearsAccumulatedTurnsWithoutTurningTheChassis() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        MotionVector start = hardware.drive.getPosition();
        double chassisHeading = 2 * Math.PI + 0.4;
        hardware.drive.setPosition(new MotionVector(start.x, start.y, chassisHeading));
        hardware.pinpoint.update();
        assertEquals(chassisHeading, hardware.pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS), 1e-6);

        hardware.pinpoint.resetPosAndIMU();
        assertEquals(0.0, hardware.pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS), 1e-6);
        MotionVector actual = hardware.drive.getPosition();
        assertEquals(start.x, actual.x, 1e-6);
        assertEquals(start.y, actual.y, 1e-6);
        assertEquals(chassisHeading, actual.theta, 1e-6);
    }

    @Test public void incorrectPinpointOffsetsReportTranslationDuringAnInPlaceTurn() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        MotionVector start = hardware.drive.getPosition();
        hardware.pinpoint.setOffsets(0, 0, DistanceUnit.INCH);
        setWheel(hardware, "LFMotor", Direction.REVERSE, 0.5);
        setWheel(hardware, "RFMotor", Direction.FORWARD, -0.5);
        setWheel(hardware, "LBMotor", Direction.REVERSE, 0.5);
        setWheel(hardware, "RBMotor", Direction.FORWARD, -0.5);
        for (int i = 0; i < 30; i++) {
            hardware.advancePhysics(0.01);
            hardware.pinpoint.update();
        }
        MotionVector actual = hardware.drive.getPosition();
        assertEquals(start.x, actual.x, 1e-6);
        assertEquals(start.y, actual.y, 1e-6);
        assertTrue(Math.abs(actual.theta - start.theta) > 0.1);
        assertTrue("Incorrect offsets should create a detectable position error during rotation",
                Math.hypot(hardware.pinpoint.getPosX(DistanceUnit.INCH) - start.x,
                        hardware.pinpoint.getPosY(DistanceUnit.INCH) - start.y) > 0.25);
    }

    @Test public void delayedHostTickCannotIntegrateAnUnboundedTimeStep() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(12.0);
        assertEquals(12.0, hardware.get(VoltageSensor.class, "voltageSensor").getVoltage(), 0);
        driveForward(hardware, Direction.REVERSE);
        hardware.updateAt(0);
        hardware.updateAt(120_000_000_000L);
        assertEquals(30, hardware.getDeltaTime(), 1e-9);
        assertTrue(Double.isFinite(hardware.drive.getPosition().x));
    }

    @Test public void delayedHostTickPreservesAMovingShotWithTheSameElapsedTime() {
        SimBiobuzzHardware regular = readyToShoot(600);
        SimBiobuzzHardware delayed = readyToShoot(600);
        long start = 1_000_000_000L;
        for (SimBiobuzzHardware hardware : new SimBiobuzzHardware[]{regular, delayed}) {
            driveForward(hardware, Direction.REVERSE);
            hardware.updateAt(start);
        }

        for (long elapsed = 5_000_000L; elapsed <= 250_000_000L; elapsed += 5_000_000L) {
            regular.updateAt(start + elapsed);
        }
        delayed.updateAt(start + 250_000_000L);

        assertEquals(1, regular.movingShots);
        assertEquals("A paused host still has powered rollers and a moving chassis",
                regular.movingShots, delayed.movingShots);
        assertEquals(regular.drive.getPosition().x, delayed.drive.getPosition().x, 0.02);
        assertEquals(regular.flywheel.getRPM(), delayed.flywheel.getRPM(), 1);
    }

    @Test public void stopClearsMotorCommandsWhileTheChassisAndFlywheelCoast() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        driveForward(hardware, Direction.REVERSE);
        hardware.flywheel.setPower(0.5);
        hardware.advancePhysics(0.7);
        MotionVector positionAtStop = hardware.drive.getPosition();
        double speedAtStop = hardware.drive.getVelocity().x;
        double rpmAtStop = hardware.flywheel.getRPM();
        int ticksAtStop = hardware.flywheel.getCurrentPosition();
        assertTrue(speedAtStop > 10 && rpmAtStop > 1000);

        hardware.resetAt(1_000_000_000L);

        assertEquals(0.0, hardware.get(DcMotorEx.class, "LFMotor").getPower(), 0.0);
        assertEquals(0.0, hardware.flywheel.getPower(), 0.0);
        assertEquals(speedAtStop, hardware.drive.getVelocity().x, 1e-9);
        assertEquals(rpmAtStop, hardware.flywheel.getRPM(), 1e-9);

        hardware.prepareOpModeAt(false, 1_150_000_000L);
        assertTrue(hardware.drive.getPosition().x > positionAtStop.x + 1.0);
        assertTrue(hardware.drive.getVelocity().x < speedAtStop);
        assertTrue(hardware.flywheel.getRPM() > 0 && hardware.flywheel.getRPM() < rpmAtStop);
        assertTrue(hardware.flywheel.getCurrentPosition() > ticksAtStop);
    }

    @Test public void longDisabledIntervalSettlesBeforeTheNextInit() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        driveForward(hardware, Direction.REVERSE);
        hardware.flywheel.setPower(0.5);
        hardware.advancePhysics(0.7);
        double xAtStop = hardware.drive.getPosition().x;

        hardware.resetAt(1_000_000_000L);
        hardware.prepareOpModeAt(false, 120_000_000_000L);

        assertTrue(hardware.drive.getPosition().x > xAtStop + 1.0);
        assertEquals(0, hardware.drive.getVelocity().magnitude(), 0.0);
        assertEquals(0, hardware.flywheel.getRPM(), 0.0);
    }

    @Test public void transferCounterFollowsTheDirectionOfItsSdkMotorPort() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);

        DcMotorEx counter = hardware.get(DcMotorEx.class, "LFMotor");
        int forward = counter.getCurrentPosition();
        assertTrue("An ejected ball should register physical counter travel", forward != 0);

        counter.setDirection(Direction.REVERSE);
        assertEquals(-forward, counter.getCurrentPosition());
        assertEquals(-forward, ((DcMotorEx) hardware.get("LFMotor")).getCurrentPosition());
        assertEquals(2, hardware.ballsLoaded());
    }

    @Test public void resettingTheTransferCounterStopsTheLeftFrontWheelAndRebasesTheEncoder() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());

        DcMotorEx counter = hardware.get(DcMotorEx.class, "LFMotor");
        assertTrue(counter.getCurrentPosition() < 0);
        counter.setPower(1);
        counter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        assertEquals(0, counter.getCurrentPosition());
        assertEquals(DcMotor.RunMode.STOP_AND_RESET_ENCODER, counter.getMode());
        counter.setPower(0.7);
        MotionVector before = hardware.drive.getPosition();
        hardware.advancePhysics(0.3);
        assertEquals(before.x, hardware.drive.getPosition().x, 1e-8);
        assertEquals(before.y, hardware.drive.getPosition().y, 1e-8);
        assertEquals(before.theta, hardware.drive.getPosition().theta, 1e-8);

        assertEquals(1, hardware.ballsLoaded());
        assertEquals(-2730, counter.getCurrentPosition());
        counter.setDirection(Direction.REVERSE);
        assertEquals(2730, counter.getCurrentPosition());
        counter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        assertEquals(2730, counter.getCurrentPosition());
        assertEquals(-0.7, counter.getPower(), 0);
        hardware.advancePhysics(0.25);
        assertTrue("The restored wheel command should move the chassis",
                hardware.drive.getPosition().x < before.x - 0.01);
    }

    @Test public void threeCounterPassagesMakeExactlyOneEncoderRevolution() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(1.5);
        assertEquals(0, hardware.ballsLoaded());
        assertEquals(-8192, hardware.get(DcMotorEx.class, "LFMotor").getCurrentPosition());
    }

    @Test public void intakeDigitalPortReadsItsOutputUntilTheNextInitRestoresInputMode() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        DigitalChannel sensor = hardware.get(DigitalChannel.class, "IntakeDistanceSensor");
        assertEquals(DigitalChannel.Mode.INPUT, sensor.getMode());
        assertTrue(sensor.getState());
        sensor.setState(false);
        assertTrue("Writing to an input must not change the sensed level", sensor.getState());

        sensor.setMode(DigitalChannel.Mode.OUTPUT);
        assertEquals(DigitalChannel.Mode.OUTPUT, sensor.getMode());
        assertFalse("A newly configured output starts low", sensor.getState());
        sensor.setState(true);
        sensor.setMode(DigitalChannel.Mode.OUTPUT);
        assertTrue("Reapplying output mode must preserve the output bit", sensor.getState());
        sensor.setState(false);

        hardware.prepareOpModeAt(false, 1_000_000_000L);
        assertEquals(DigitalChannel.Mode.INPUT, sensor.getMode());
        assertTrue("The full intake should again be visible to user INIT", sensor.getState());
        sensor.setMode(DigitalChannel.Mode.OUTPUT);
        assertFalse(sensor.getState());
    }

    @Test public void collectingRequiresAStagedBallAndStopDoesNotReloadInventory() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        DigitalChannel sensor = hardware.get(DigitalChannel.class, "IntakeDistanceSensor");
        assertTrue(sensor.getState());
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertFalse(sensor.getState());

        hardware.reset();
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(0.6);
        assertFalse(sensor.getState());
        hardware.offerIntakeBall();
        hardware.advancePhysics(0.4);
        assertTrue(sensor.getState());
    }

    @Test public void turretEncodersReportTheControlHubLimitAndTheirOwnPorts() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        AnalogInput left = hardware.get(AnalogInput.class, "TurretServoEncoder1");
        AnalogInput right = hardware.get(AnalogInput.class, "TurretServoEncoder2");
        assertEquals(3.3, left.getMaxVoltage(), 0);
        assertEquals(3.3, right.getMaxVoltage(), 0);
        assertTrue(left.getConnectionInfo().endsWith("analog port 0"));
        assertTrue(right.getConnectionInfo().endsWith("analog port 1"));
    }

    @Test public void turretEncoderSamplesUseCalibratedMillivoltsAndWrap() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        AnalogInput left = hardware.get(AnalogInput.class, "TurretServoEncoder1");
        AnalogInput right = hardware.get(AnalogInput.class, "TurretServoEncoder2");
        hardware.turretAngle = Math.PI / 2;
        assertEquals(2.447, left.getVoltage(), 1e-9);
        assertEquals(2.475, right.getVoltage(), 1e-9);

        hardware.turretAngle = Math.PI - 0.002;
        assertEquals(3.262, left.getVoltage(), 1e-9);
        assertEquals(3.299, right.getVoltage(), 1e-9);
        hardware.turretAngle = Math.PI;
        assertEquals(0, left.getVoltage(), 0);
        assertEquals(0, right.getVoltage(), 0);
    }

    @Test public void reversedTurretServoFightsTheOtherServo() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        CRServo right = hardware.get(CRServo.class, "RTurretServo");
        left.setDirection(Direction.REVERSE);
        right.setDirection(Direction.REVERSE);
        left.setPower(0.5);
        right.setPower(0.5);
        hardware.advancePhysics(0.2);
        double pairedTravel = hardware.turretAngle;
        assertTrue(pairedTravel > 0.2);

        right.setDirection(Direction.FORWARD);
        right.setPower(0.5);
        hardware.advancePhysics(0.2);
        assertEquals("Opposing turret servos should not produce net motion", pairedTravel, hardware.turretAngle, 1e-9);

        right.setPower(0);
        hardware.advancePhysics(0.2);
        assertEquals("One servo should supply half of the paired effort", pairedTravel * 1.5, hardware.turretAngle, 1e-9);
    }

    @Test public void slowTransferTakesLongerToCollectThanFullSpeed() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        DigitalChannel sensor = hardware.get(DigitalChannel.class, "IntakeDistanceSensor");
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertFalse(sensor.getState());
        hardware.intake.setPower(1);
        hardware.transfer.setPower(0.25);
        hardware.advancePhysics(1.0);
        hardware.offerIntakeBall();
        hardware.advancePhysics(0.45);
        assertFalse("A quarter-power transfer should take longer than a full-power cycle", sensor.getState());
        hardware.advancePhysics(1.45);
        assertTrue("The staged ball should arrive once the transfer has moved far enough", sensor.getState());
    }

    @Test public void partiallyCollectedBallKeepsItsProgressAcrossAStopAndRestart() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());

        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(1.0);
        hardware.offerIntakeBall();
        hardware.advancePhysics(0.24);
        assertEquals("The ball is still in transit", 2, hardware.ballsLoaded());

        hardware.resetAt(1_000_000_000L);
        hardware.prepareOpModeAt(false, 1_200_000_000L);
        assertEquals("Stopping must not complete the transfer", 2, hardware.ballsLoaded());
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(0.16);
        assertEquals("The ball should only need the remaining travel", 3, hardware.ballsLoaded());
    }

    @Test public void ejectedBallCanBeRecoveredFromTheFieldAfterRestart() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        MotionVector ejectionPose = new MotionVector(34, 35, Math.PI / 2);
        hardware.drive.setPosition(ejectionPose);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());

        hardware.resetAt(1_000_000_000L);
        hardware.prepareOpModeAt(false, 11_000_000_000L);
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(0.7);
        assertEquals("The ejected ball should come to rest beyond the intake", 2, hardware.ballsLoaded());

        hardware.drive.setPosition(new MotionVector(ejectionPose.x, ejectionPose.y + 6, ejectionPose.theta));
        hardware.advancePhysics(0.55);
        assertEquals("Driving the physical intake to the ball should recover it", 3, hardware.ballsLoaded());
    }

    @Test public void fieldBallPickupRequiresThePhysicalIntakeToReachIt() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());
        hardware.reset();
        hardware.configureFieldBalls("50,35");
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);

        hardware.advancePhysics(0.6);
        assertEquals("A powered intake should not collect a ball out of reach", 2, hardware.ballsLoaded());
        hardware.drive.setPosition(new MotionVector(40, 35, Math.PI));
        hardware.advancePhysics(0.6);
        assertEquals("A powered intake should not collect from behind the robot", 2, hardware.ballsLoaded());
        hardware.drive.setPosition(new MotionVector(40, 35, 0));
        hardware.advancePhysics(0.6);
        assertEquals("The intake should collect the ball after reaching it", 3, hardware.ballsLoaded());
    }

    @Test public void fieldPickupOnlyCreditsRollerTravelAfterContact() {
        SimBiobuzzHardware hardware = readyToCollect();
        driveForward(hardware, Direction.REVERSE);
        hardware.advancePhysics(0.6);
        hardware.drive.setPosition(new MotionVector(40, 35, 0));
        double leadingEdge = 40 + BioBuzzConstants.INSTANCE.getRobotLength() / 2 + 2.25;
        double ballX = leadingEdge + 0.004 * hardware.drive.getVelocity().x;
        assertTrue(ballX > leadingEdge);
        hardware.configureFieldBalls(ballX + ",35");

        hardware.advancePhysics(0.005);
        assertTrue(leadingEdge + hardware.drive.getPosition().x - 40 > ballX);
        hardware.drive.setPosition(new MotionVector(30, 110, 0));
        hardware.advancePhysics(0.332);
        assertEquals("Only the time after the intake reaches the ball counts",
                2, hardware.ballsLoaded());
        hardware.advancePhysics(0.006);
        assertEquals(3, hardware.ballsLoaded());
    }

    @Test public void intakeFindsABallCrossingTheCornerOfItsOpeningBetweenSamples() {
        SimBiobuzzHardware hardware = readyToCollect();
        setWheel(hardware, "LFMotor", Direction.REVERSE, 0);
        setWheel(hardware, "RFMotor", Direction.FORWARD, 0.8);
        setWheel(hardware, "LBMotor", Direction.REVERSE, 0.8);
        setWheel(hardware, "RBMotor", Direction.FORWARD, 0);
        hardware.advancePhysics(0.6);
        hardware.drive.setPosition(new MotionVector(40, 35, 0));
        MotionVector velocity = hardware.drive.getVelocity();
        assertTrue(velocity.x > 0 && velocity.y > 0);
        double ballX = 40 + BioBuzzConstants.INSTANCE.getRobotLength() / 2 + 2.25 + 0.001 * velocity.x;
        double ballY = 35 - 4.5 + 0.004 * velocity.y;
        hardware.configureFieldBalls(ballX + "," + ballY);

        hardware.advancePhysics(0.005);
        assertTrue("The ball is outside the intake again at the end of the step",
                hardware.drive.getPosition().y - 4.5 > ballY);
        hardware.drive.setPosition(new MotionVector(30, 110, 0));
        hardware.advancePhysics(0.4);
        assertEquals("The intake passed over the ball during the step", 3, hardware.ballsLoaded());
    }

    @Test public void pickupRequiresNetInwardTravelAcrossARollerReversal() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        hardware.drive.setPosition(new MotionVector(40, 35, 0));
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());

        hardware.transfer.setPower(1);
        hardware.advancePhysics(0.9);
        hardware.configureFieldBalls("50,35");
        hardware.intake.setPower(1);
        hardware.advancePhysics(0.085);
        double reversePosition = hardware.intake.getRawRevolutions();
        assertTrue(hardware.intake.getRPM() < 0);

        hardware.advancePhysics(0.003);
        assertTrue(hardware.intake.getRPM() > 0);
        assertTrue(hardware.intake.getRawRevolutions() < reversePosition);

        hardware.drive.setPosition(new MotionVector(20, 35, 0));
        hardware.advancePhysics(0.6);
        assertEquals("The intake was still moving outward on balance when it could reach the ball",
                2, hardware.ballsLoaded());
        hardware.drive.setPosition(new MotionVector(40, 35, 0));
        hardware.advancePhysics(0.5);
        assertEquals(3, hardware.ballsLoaded());
    }

    @Test public void stationaryShotIntoOneCellDoesNotRegisterForAnotherCell() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        hardware.drive.setPosition(new MotionVector(15, 86, 0));
        ticksUntilHit(1, hardware);
        assertEquals(1, hardware.hitsAt(HivePosition.RedNonAudience));
        assertEquals(0, hardware.hitsAt(HivePosition.RedAudience));
        assertEquals(0, hardware.movingHitsAt(HivePosition.RedNonAudience));
    }

    @Test public void planarShotCanGrazeACellBetweenPhysicsSamples() {
        SimBiobuzzHardware grazing = readyToShoot(0);
        SimBiobuzzHardware missing = readyToShoot(0);
        // Put the closest approach midway between the 100 ms and 105 ms samples.
        double speed = SimBiobuzzHardware.PROJECTILE_SPEED
                * grazing.flywheel.getRPM() / SimBiobuzzHardware.REFERENCE_SHOT_RPM;
        double robotX = 58 - speed * 0.1045 + 28.0 / 25.4;
        grazing.drive.setPosition(new MotionVector(robotX, 57.999, 0));
        missing.drive.setPosition(new MotionVector(robotX, 58.001, 0));
        stepUntilShot(1, grazing, missing);

        grazing.advancePhysics(0.100);
        missing.advancePhysics(0.100);
        assertEquals(0, grazing.hits);
        grazing.advancePhysics(0.005);
        missing.advancePhysics(0.005);
        assertEquals("The shot passes through the cell before the next sample",
                1, grazing.hitsAt(HivePosition.RedAudience));
        assertEquals("A shot just outside the cell still misses", 0, missing.hits);
    }

    @Test public void ballisticShotMustDescendThroughTheCellOpening() {
        SimBiobuzzHardware onTarget = readyToShoot(0);
        onTarget.configureBallisticShots(SimBallisticShot.parse("20,61,80,3000,40"));
        ticksUntilHit(1, onTarget);
        assertEquals(1, onTarget.hitsAt(HivePosition.RedAudience));

        SimBiobuzzHardware below = readyToShoot(0);
        below.configureBallisticShots(SimBallisticShot.parse("20,20,130,3000,40"));
        below.advancePhysics(1.8);
        assertEquals(3, below.shots);
        assertEquals(0, below.hitsAt(HivePosition.RedAudience));

        SimBiobuzzHardware above = readyToShoot(0);
        above.configureBallisticShots(SimBallisticShot.parse("20,70,80,3000,40"));
        above.advancePhysics(1.8);
        assertEquals(3, above.shots);
        assertEquals(0, above.hitsAt(HivePosition.RedAudience));

        SimBiobuzzHardware rising = readyToShoot(0);
        rising.drive.setPosition(new MotionVector(44.4, 54, 0));
        rising.configureBallisticShots(SimBallisticShot.parse("20,61,80,3000,40"));
        rising.advancePhysics(1.8);
        assertEquals(3, rising.shots);
        assertEquals("The ball crossed this cell at opening height on the way up", 0,
                rising.hitsAt(HivePosition.RedAudience));
    }

    @Test public void ballisticMissLandsOnTheFieldAndCanBeCollected() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        hardware.configureBallisticShots(SimBallisticShot.parse("18,0,80,3000,40"));
        stepUntilShot(1, hardware);
        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        hardware.advancePhysics(0.6);
        assertEquals(0, hardware.hits);
        assertEquals(2, hardware.ballsLoaded());

        hardware.drive.setPosition(new MotionVector(38.3 - BioBuzzConstants.INSTANCE.getRobotLength() / 2, 54, 0));
        hardware.advancePhysics(0.6);
        assertEquals(3, hardware.ballsLoaded());
    }

    @Test public void projectileInFlightDoesNotScoreForTheNextOpMode() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        hardware.prepareOpMode(true);
        hardware.drive.setPosition(new MotionVector(40, 54, 0));
        hardware.flywheel.setPower(0.45);
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(0.8);
        hardware.get(Servo.class, "BlockerServo").setPosition(0.43);
        stepUntilShot(1, hardware);
        assertEquals(1, hardware.shots);
        assertEquals(0, hardware.hits);

        hardware.reset();
        hardware.prepareOpMode(false);
        hardware.advancePhysics(0.5);
        assertEquals(0, hardware.shots);
        assertEquals("A shot launched in Auto should not count as a Teleop hit", 0, hardware.hits);
        assertEquals(0, hardware.hitsAt(HivePosition.RedAudience));
    }

    @Test public void shotWaitsForThePhysicalBlockerToClear() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        assertEquals(Shooter.BLOCKER_RETRACTED_POSITION,
                hardware.get(Servo.class, "BlockerServo").getPosition(), 0);

        hardware.advancePhysics(0.22);
        assertEquals("The servo needs travel time before a ball can feed", 0, hardware.shots);
        assertEquals(3, hardware.ballsLoaded());
        stepUntilShot(1, hardware);
        assertEquals(2, hardware.ballsLoaded());
    }

    @Test public void feedDoesNotUseTimeBeforeTheGateClearsInsideAPhysicsStep() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        // The nominal gate first clears at roughly 46.3 ms.
        hardware.advancePhysics(0.048);
        hardware.advancePhysics(0.1885);
        assertEquals("The gate has been clear for less than one ball's transit", 0, hardware.shots);
        hardware.advancePhysics(0.004);
        assertEquals(1, hardware.shots);
    }

    @Test public void shotWaitsForTheSlowerRollerToTravelFarEnoughDuringSpinUp() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        hardware.flywheel.setPower(0.5);
        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        hardware.advancePhysics(2);

        hardware.intake.setPower(1);
        hardware.transfer.setPower(0.75);
        hardware.advancePhysics(0.47);

        double requiredRevolutions = 0.20 * hardware.transfer.getMaxRPM() / 60;
        assertTrue(hardware.intake.getRawRevolutions() > requiredRevolutions);
        assertTrue(hardware.transfer.getRawRevolutions() < requiredRevolutions);
        assertEquals("The transfer has not turned far enough to launch the ball", 0, hardware.shots);

        hardware.advancePhysics(0.004);
        assertTrue(hardware.transfer.getRawRevolutions() > requiredRevolutions);
        assertEquals(1, hardware.shots);
    }

    @Test public void rollerDirectionChangeAffectsReadingsBeforeItAffectsTheShaft() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        DcMotorEx motor = hardware.get(DcMotorEx.class, "TransferMotor");
        int encoder = motor.getCurrentPosition();
        double velocity = motor.getVelocity();
        double radiansPerSecond = motor.getVelocity(AngleUnit.RADIANS);
        motor.setDirection(Direction.REVERSE);

        assertEquals("Changing direction alone must leave the previous controller command active",
                1, hardware.transfer.getAppliedPower(), 0);
        assertEquals(-1, motor.getPower(), 0);
        assertEquals(-encoder, motor.getCurrentPosition());
        assertEquals(-velocity, motor.getVelocity(), 0);
        assertEquals(-radiansPerSecond, motor.getVelocity(AngleUnit.RADIANS), 0);
        stepUntilShot(1, hardware);

        motor.setPower(1);
        assertEquals("The next power write should use the new direction",
                -1, hardware.transfer.getAppliedPower(), 0);
        hardware.reset();
        assertEquals(Direction.FORWARD, motor.getDirection());
        assertEquals(0, motor.getPower(), 0);
    }

    @Test public void changingDirectionDoesNotMoveAnExistingPositionTarget() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13);
        DcMotorEx motor = hardware.get(DcMotorEx.class, "TransferMotor");
        motor.setDirection(Direction.REVERSE);
        motor.setTargetPosition(120);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(-0.5);
        assertEquals("Position control uses the magnitude of the power command", 0.5, motor.getPower(), 0);
        assertEquals(-120, hardware.transfer.getTargetPosition());
        hardware.advancePhysics(0.2);
        assertTrue(motor.getCurrentPosition() > 0);

        motor.setDirection(Direction.FORWARD);
        assertEquals("The reported target uses the new reference direction", -120, motor.getTargetPosition());
        hardware.advancePhysics(0.2);
        assertTrue("The shaft still travels toward the controller's original target",
                hardware.transfer.getRawRevolutions() < 0);
    }

    @Test public void disabledRollerPausesFeedWhileItsShaftCoasts() {
        for (String name : new String[] {"IntakeMotor", "TransferMotor"}) {
            SimBiobuzzHardware hardware = readyToShoot(0);
            DcMotorEx motor = hardware.get(DcMotorEx.class, name);
            hardware.advancePhysics(0.19);
            assertEquals(0, hardware.shots);
            motor.setMotorDisable();
            hardware.advancePhysics(0.15);

            assertEquals(1, motor.getPower(), 0);
            assertTrue("The disabled shaft still has momentum", motor.getVelocity() > 0);
            assertEquals(name + " is disabled and should pause the ball feed", 0, hardware.shots);

            motor.setMotorEnable();
            hardware.advancePhysics(0.08);
            assertEquals("The ball resumes the remaining travel on reenable", 1, hardware.shots);
        }
    }

    @Test public void feedKeepsTheClearPortionOfAClosingGateStep() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        hardware.advancePhysics(0.205);
        assertEquals(0, hardware.shots);

        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        hardware.advancePhysics(0.035);
        assertTrue(hardware.physicalBlocker < 0.35);
        assertEquals("The ball can finish its transit before the gate reaches the clearance point",
                1, hardware.shots);
    }

    @Test public void brieflyClosingTheBlockerPausesAnInProgressShot() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        Servo gate = hardware.get(Servo.class, "BlockerServo");
        hardware.advancePhysics(0.12);
        assertEquals(0, hardware.shots);

        gate.setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        hardware.advancePhysics(0.25);
        assertEquals(0, hardware.shots);
        assertEquals(3, hardware.ballsLoaded());

        gate.setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        hardware.advancePhysics(0.14);
        assertEquals(1, hardware.shots);
        assertEquals(2, hardware.ballsLoaded());
    }

    @Test public void disablingBlockerPwmStopsGateTravelUntilACommandReenablesIt() {
        SimBiobuzzHardware hardware = readyToShoot(0);
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        hardware.advancePhysics(0.02);
        double pausedPosition = hardware.physicalBlocker;
        gate.setPwmDisable();
        hardware.advancePhysics(0.35);
        assertEquals("The disabled gate should stop progressing toward its command",
                pausedPosition, hardware.physicalBlocker, 1e-9);
        assertEquals(0, hardware.shots);

        gate.setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        assertTrue(gate.isPwmEnabled());
        hardware.advancePhysics(0.27);
        assertEquals(1, hardware.shots);
    }

    @Test public void blockerUsesTheSdkDirectionAndScaleBeforeSendingPwm() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        double low = PwmControl.PwmRange.defaultRange.usPulseLower;
        double high = PwmControl.PwmRange.defaultRange.usPulseUpper;
        gate.setPwmRange(new PwmControl.PwmRange(low, (low + high) / 2));
        gate.setDirection(Servo.Direction.REVERSE);
        gate.scaleRange(0.2, 0.6);
        gate.setPosition(0.25);
        assertEquals(0.25, gate.getPosition(), 1e-9);
        assertEquals(low + (high - low) * 0.25, gate.getPulseWidth(), 1e-9);
        hardware.advancePhysics(0.1);
        assertEquals(0.25, hardware.physicalBlocker, 1e-9);
    }

    @Test public void disablingTurretPwmStopsTorqueUntilTheChannelIsEnabledAgain() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        CRServo left = hardware.get(CRServo.class, "LTurretServo");
        PwmControl pwm = (PwmControl) left;
        left.setPower(-0.5);
        hardware.advancePhysics(0.1);
        double angle = hardware.turretAngle;
        assertTrue(angle > 0);
        pwm.setPwmDisable();
        hardware.advancePhysics(0.1);
        assertEquals(angle, hardware.turretAngle, 1e-9);

        pwm.setPwmEnable();
        hardware.advancePhysics(0.1);
        assertEquals(angle * 2, hardware.turretAngle, 1e-9);
    }

    @Test public void servoHubPwmOperationsAffectOnlyTheChannelsOnThatHub() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        ServoImplEx led = hardware.get(ServoImplEx.class, "BackLED");
        PwmControl turret = (PwmControl) hardware.get(CRServo.class, "LTurretServo");
        gate.setPwmEnable();
        turret.setPwmEnable();
        led.setPwmEnable();
        gate.setPwmDisable();
        assertTrue(turret.isPwmEnabled());
        assertEquals(ServoController.PwmStatus.MIXED, gate.getController().getPwmStatus());

        gate.getController().pwmDisable();
        assertFalse(turret.isPwmEnabled());
        assertTrue(led.isPwmEnabled());
        assertEquals(ServoController.PwmStatus.DISABLED, gate.getController().getPwmStatus());
        gate.getController().pwmEnable();
        assertTrue(gate.isPwmEnabled());
        assertTrue(turret.isPwmEnabled());
        assertEquals(ServoController.PwmStatus.ENABLED, gate.getController().getPwmStatus());
    }

    @Test public void blockerStopsAtOpModeStopAndResumesOnTheNextCommand() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        gate.setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        hardware.advancePhysics(0.08);
        assertEquals(Shooter.BLOCKER_RETRACTED_POSITION, hardware.physicalBlocker, 1e-9);

        gate.setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        hardware.advancePhysics(0.02);
        double positionAtStop = hardware.physicalBlocker;
        assertEquals(0.3825, positionAtStop, 1e-9);
        hardware.resetAt(1_000_000_000L);
        assertFalse(gate.isPwmEnabled());
        hardware.prepareOpModeAt(false, 1_250_000_000L);
        assertFalse(gate.isPwmEnabled());
        assertEquals(Shooter.BLOCKER_ENGAGED_POSITION, hardware.blockerCommand(), 0);
        assertEquals(positionAtStop, hardware.physicalBlocker, 1e-9);
        assertEquals(0, hardware.shots);

        gate.setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        hardware.advancePhysics(0.08);
        assertEquals(Shooter.BLOCKER_ENGAGED_POSITION, hardware.physicalBlocker, 0);
        assertEquals(3, hardware.ballsLoaded());
    }

    @Test public void opModeInitRestoresServoDefaultsWithoutMovingTheMechanisms() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        ServoImplEx gate = hardware.get(ServoImplEx.class, "BlockerServo");
        ServoImplEx led = hardware.get(ServoImplEx.class, "BackLED");
        CRServo turret = hardware.get(CRServo.class, "LTurretServo");
        PwmControl.PwmRange testRange = new PwmControl.PwmRange(800, 2200);
        gate.setDirection(Servo.Direction.REVERSE);
        gate.scaleRange(0.2, 0.6);
        gate.setPwmRange(testRange);
        gate.setPosition(1);
        led.setPwmRange(testRange);
        led.setPosition(0.5);
        turret.setDirection(Direction.REVERSE);
        turret.setPower(0.5);
        hardware.advancePhysics(0.01);
        double gatePosition = hardware.physicalBlocker;
        double turretAngle = hardware.turretAngle;
        double gatePulse = gate.getPulseWidth();

        hardware.prepareOpModeAt(false, 1_000_000_000L);

        assertEquals(Servo.Direction.FORWARD, gate.getDirection());
        assertEquals(Direction.FORWARD, turret.getDirection());
        assertEquals(PwmControl.PwmRange.defaultRange, gate.getPwmRange());
        assertEquals(PwmControl.PwmRange.defaultRange, led.getPwmRange());
        assertFalse(gate.isPwmEnabled());
        assertFalse(led.isPwmEnabled());
        assertFalse(((PwmControl) turret).isPwmEnabled());
        assertEquals(gatePulse, gate.getPulseWidth(), 0);
        hardware.advancePhysics(0.1);
        assertEquals(gatePosition, hardware.physicalBlocker, 0);
        assertEquals(turretAngle, hardware.turretAngle, 0);
        gate.setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        assertEquals(Shooter.BLOCKER_ENGAGED_POSITION, hardware.blockerCommand(), 0);
    }

    @Test public void blockerUsesTheConfiguredTravelTime() {
        double travelSeconds = Double.parseDouble(System.getProperty("biobuzz.simBlockerTravelSeconds", "0.08"));
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        double closed = hardware.physicalBlocker;
        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        hardware.advancePhysics(travelSeconds / 2);
        assertEquals((closed + hardware.blockerCommand()) / 2, hardware.physicalBlocker, 1e-9);
    }

    @Test public void ballLoadBeginsRecoveringAtReleaseInsideThePhysicsStep() {
        SimBiobuzzHardware whole = readyToShoot(600);
        SimBiobuzzHardware split = readyToShoot(600);
        for (SimBiobuzzHardware run : new SimBiobuzzHardware[]{whole, split}) {
            Servo gate = run.get(Servo.class, "BlockerServo");
            gate.setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
            run.advancePhysics(6.0); // Settle both rollers so only release timing affects the comparison.
            gate.setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
            driveForward(run, Direction.REVERSE);
            run.advancePhysics(0.235);
            assertEquals(0, run.shots);
        }

        whole.advancePhysics(0.005);
        split.advancePhysics(0.004);
        assertEquals(1, split.movingShots);
        split.advancePhysics(0.001);
        assertEquals(1, whole.movingShots);
        assertEquals(split.flywheel.getRPM(), whole.flywheel.getRPM(), 1e-6);
        assertEquals(split.flywheel.getRawRevolutions(), whole.flywheel.getRawRevolutions(), 1e-9);
    }

    @Test public void ballLoadReducesEncoderSpeedAndCarriesIntoTheNextShot() {
        SimBiobuzzHardware unloaded = readyToShoot(0);
        SimBiobuzzHardware loaded = readyToShoot(600);
        stepUntilShot(1, unloaded, loaded);

        DcMotorEx motor = loaded.get(DcMotorEx.class, "ShooterMotor1");
        double remainingLoss = unloaded.flywheel.getRPM() - loaded.flywheel.getRPM();
        assertTrue("At most one physics step of recovery has elapsed", remainingLoss > 588 && remainingLoss <= 600);
        double revolutionsLost = unloaded.flywheel.getRawRevolutions() - loaded.flywheel.getRawRevolutions();
        assertTrue(revolutionsLost >= 0 && revolutionsLost < 600 * 0.005 / 60);
        assertEquals(loaded.flywheel.getRPM(), motor.getVelocity() * 60 / Shooter.FLYWHEEL_ENCODER_TICKS_PER_REV, 1e-6);
        assertTrue("The slower shaft must draw more current at the same command",
                motor.getCurrent(CurrentUnit.AMPS) > unloaded.flywheel.getCurrent(CurrentUnit.AMPS));
        assertEquals(unloaded.flywheel.getPower(), motor.getPower(), 0);

        stepUntilShot(2, unloaded, loaded);
        assertTrue("The second shot must inherit any remaining loss from the first",
                unloaded.flywheel.getRPM() - loaded.flywheel.getRPM() > 600);
        double rpmAfterSecondShot = loaded.flywheel.getRPM();
        loaded.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_ENGAGED_POSITION);
        loaded.advancePhysics(1.0);
        assertTrue("The powered motor should recover toward its no-ball speed",
                loaded.flywheel.getRPM() > rpmAfterSecondShot + 600);
        assertEquals(2, loaded.shots);
    }

    @Test public void replayRetainsEachReleaseInsideOnePhysicsUpdate() throws Exception {
        SimBiobuzzHardware hardware = readyToShoot(600);
        hardware.prepareOpModeAt(false, 0);
        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        hardware.drive.setPosition(new MotionVector(15, 54, Math.PI / 2));
        hardware.turretAngle = Math.PI / 6;
        setWheel(hardware, "LFMotor", Direction.REVERSE, 0.95);
        setWheel(hardware, "LBMotor", Direction.REVERSE, 0.95);
        setWheel(hardware, "RFMotor", Direction.FORWARD, 0.25);
        setWheel(hardware, "RBMotor", Direction.FORWARD, 0.25);
        double settledRpm = hardware.flywheel.getRPM();

        Logger.reset();
        Logger.disableConsoleCapture();
        Logger.start();
        try {
            Logger.periodicBeforeUser();
            hardware.advancePhysics(0.5);
            assertEquals(2, hardware.movingShots);
            RLOGEncoder encoder = new RLOGEncoder();
            encoder.encodeTable(LogTable.clone(Logger.getEntry()), true);
            try (DataInputStream input = new DataInputStream(new ByteArrayInputStream(encoder.getOutput().array()))) {
                LogTable replay = new RLOGDecoder().decodeTable(input);
                String first = "RealOutputs/Biobuzz/Shot releases/1/";
                String second = "RealOutputs/Biobuzz/Shot releases/2/";
                double firstTime = replay.get(first + "Plant release time since INIT (seconds)", -1.0);
                double secondTime = replay.get(second + "Plant release time since INIT (seconds)", -1.0);
                assertTrue("The first release must be recorded inside the update", firstTime > 0.2 && firstTime < 0.3);
                assertTrue("The second release must have its own time", secondTime > firstTime && secondTime < 0.5);
                double firstRpm = replay.get(first + "Flywheel RPM before release", -1.0);
                double secondRpm = replay.get(second + "Flywheel RPM before release", -1.0);
                assertEquals(settledRpm, firstRpm, 3.0);
                assertTrue("The second shot still carries the first ball's load", secondRpm > 1400 && secondRpm < firstRpm);
                assertTrue(replay.get(first + "Release Y (Pedro inches)", 0.0) > 54);
                assertNotNull(replay.get(first + "Release pose (FTC meters)", Pose2d.struct, (Pose2d) null));
                assertTrue(replay.get(first + "Chassis VY (inches per second)", 0.0) > 5);
                assertTrue("The chassis should be turning clockwise",
                        replay.get(first + "Chassis omega (radians per second)", 0.0) < -0.1);
                assertTrue(replay.get(first + "Pivot offset Y (Pedro inches)", 0.0) < -1.0);
                double bearing = replay.get(first + "Launch bearing (degrees)", -1.0);
                assertTrue(bearing > 40 && bearing < 80);
            }
        } finally {
            Logger.end();
            Logger.reset();
        }
    }

    @Test public void largeBallLoadCanStopTheFlywheelWithoutReversingIt() {
        SimBiobuzzHardware hardware = readyToShoot(5000);
        stepUntilShot(1, hardware);
        double rpmAfterStep = hardware.flywheel.getRPM();
        assertTrue("The stalled motor can only recover for the rest of the 5 ms step",
                rpmAfterStep >= 0 && rpmAfterStep < 75);
        hardware.advancePhysics(0.005);
        assertTrue("The shaft should accelerate forward after stalling", hardware.flywheel.getRPM() > rpmAfterStep);
        assertEquals(1, hardware.shots);
    }

    @Test public void firstBallUsesPreShotSpeedAndSecondBallArrivesLaterWithLoad() {
        SimBiobuzzHardware unloaded = readyToShoot(0);
        SimBiobuzzHardware loaded = readyToShoot(600);
        assertEquals("The first ball should launch at the same speed", ticksUntilHit(1, unloaded), ticksUntilHit(1, loaded));
        assertTrue("The second ball should take longer to arrive while the wheel is recovering",
                ticksUntilHit(2, loaded) > ticksUntilHit(2, unloaded));
    }

    private static SimBiobuzzHardware readyToCollect() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0);
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.65);
        assertEquals(2, hardware.ballsLoaded());
        hardware.configureFieldBalls("");
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(4);
        return hardware;
    }

    private static SimBiobuzzHardware readyToShoot(double dropRpm) {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(13.0, dropRpm);
        hardware.drive.setPosition(new MotionVector(15, 54, 0));
        hardware.flywheel.setPower(0.5);
        hardware.intake.setPower(1);
        hardware.transfer.setPower(1);
        hardware.advancePhysics(2.0);
        hardware.get(Servo.class, "BlockerServo").setPosition(Shooter.BLOCKER_RETRACTED_POSITION);
        return hardware;
    }

    private static int ticksUntilHit(int hits, SimBiobuzzHardware run) {
        int steps = 0;
        while (steps < 200 && run.hits < hits) {
            run.advancePhysics(0.005);
            steps++;
        }
        assertEquals(hits, run.hits);
        return steps;
    }

    private static void stepUntilShot(int shots, SimBiobuzzHardware... runs) {
        for (int i = 0; i < 100 && runs[0].shots < shots; i++) {
            for (SimBiobuzzHardware run : runs) run.advancePhysics(0.005);
        }
        for (SimBiobuzzHardware run : runs) assertEquals(shots, run.shots);
    }

    private static void driveForward(SimBiobuzzHardware hardware, Direction frontLeft) {
        driveForward(hardware, frontLeft, 0.5);
    }

    private static void driveForward(SimBiobuzzHardware hardware, Direction frontLeft, double power) {
        setWheel(hardware, "LFMotor", frontLeft, power);
        setWheel(hardware, "RFMotor", Direction.FORWARD, power);
        setWheel(hardware, "LBMotor", Direction.REVERSE, power);
        setWheel(hardware, "RBMotor", Direction.FORWARD, power);
    }

    private static void setWheel(SimBiobuzzHardware hardware, String name, Direction direction, double power) {
        DcMotorEx motor = hardware.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setPower(power);
    }
}
