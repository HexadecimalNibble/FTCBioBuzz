package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.junit.Test;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;
import javax.xml.parsers.DocumentBuilderFactory;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.Map;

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

    @Test public void delayedHostTickCannotIntegrateAnUnboundedTimeStep() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(12.0);
        assertEquals(12.0, hardware.get(VoltageSensor.class, "voltageSensor").getVoltage(), 0);
        driveForward(hardware, Direction.REVERSE);
        hardware.updateAt(100_000_000);
        hardware.updateAt(2_100_000_000);
        assertEquals(0.1, hardware.getDeltaTime(), 1e-9);
        assertTrue(hardware.drive.getPosition().x < 39);
    }

    @Test public void collectingRequiresAStagedBallAndStopDoesNotReloadInventory() {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        DigitalChannel sensor = hardware.get(DigitalChannel.class, "IntakeDistanceSensor");
        assertTrue(sensor.getState());
        hardware.intake.setPower(-1);
        hardware.transfer.setPower(-1);
        hardware.advancePhysics(0.4);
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

    private static void driveForward(SimBiobuzzHardware hardware, Direction frontLeft) {
        setWheel(hardware, "LFMotor", frontLeft);
        setWheel(hardware, "RFMotor", Direction.FORWARD);
        setWheel(hardware, "LBMotor", Direction.REVERSE);
        setWheel(hardware, "RBMotor", Direction.FORWARD);
    }

    private static void setWheel(SimBiobuzzHardware hardware, String name, Direction direction) {
        DcMotorEx motor = hardware.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setPower(0.5);
    }
}
