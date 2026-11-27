package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.SimHardwareMechanism;
import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.hardware.devices.SimPinpoint;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.robot.HivePosition;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose2d;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

import static org.mockito.AdditionalAnswers.delegatesTo;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

final class SimBiobuzzHardware extends SimHardwareMap {
    static final double PROJECTILE_SPEED = 130.0; // Approximate horizontal speed in inches/s.
    private static final MotionVector TELEOP_START = new MotionVector(34, 35, 0);
    private static final int CAPACITY = 3;
    private static final double TURRET_OFFSET = -28.0 / 25.4;
    private static final double HIVE_RADIUS = 4.0;

    final SimulatedMecanum drive;
    final SimMotor flywheel;
    final SimMotor intake;
    final SimMotor transfer;
    private final Map<String, DcMotorImplEx> nextMotors = new HashMap<>();
    private final List<Projectile> projectiles = new ArrayList<>();
    private double turretPower;
    double turretAngle;
    double blocker;
    private double feedTime;
    private int balls;
    private int transferEncoderTicks;
    int shots;
    int movingShots;
    int hits;

    SimBiobuzzHardware() {
        SimMecanumConfig config = new SimMecanumConfig();
        config.frontLeftMotorName = PedroConstants.drivetrainConfig.frontLeftName.get();
        config.frontRightMotorName = PedroConstants.drivetrainConfig.frontRightName.get();
        config.backLeftMotorName = PedroConstants.drivetrainConfig.backLeftName.get();
        config.backRightMotorName = PedroConstants.drivetrainConfig.backRightName.get();
        config.wheelbase = 16;
        config.trackWidth = 16;
        config.wheelRadius = 1.889765;
        config.staticVelocityRegion = 4;
        config.staticFriction = 30;
        config.maxAcceleration = 250;
        config.turnNaturalDeceleration = 2.5;
        config.maxTurnAccel = 10;
        config.maxAngularVelocity = 8;
        config.field = SeasonField.BIOBUZZ;
        config.robotGeometry = new RobotGeometry(BioBuzzConstants.INSTANCE.getRobotWidth(),
                BioBuzzConstants.INSTANCE.getRobotLength(), 0, 0);
        config.robotModel = SourceType.ROBOT_MECANUM_BASE;
        config.foresightConfig = PedroConstants.foresightConfig;

        drive = register(new SimulatedMecanum(config));
        register("pinpoint", new SimPinpoint(drive));
        flywheel = register("ShooterMotor1", motor(6000, 28));
        intake = register("IntakeMotor", motor(2000));
        transfer = register("TransferMotor", motor(2000));
        nextMotor("ShooterMotor1", flywheel);
        nextMotor("IntakeMotor", intake);
        nextMotor("TransferMotor", transfer);
        DcMotorImplEx counter = nextMotor(config.frontLeftMotorName, get(DcMotorEx.class, config.frontLeftMotorName));
        // The transfer encoder is wired to the left-front motor port.
        doAnswer(call -> transferEncoderTicks).when(counter).getCurrentPosition();
        register("FlowerIntakeServo", servo());
        register("BackLED", servo());
        register("HoodServo", servo());
        ServoImplEx blockerServo = servo();
        doAnswer(call -> { blocker = call.getArgument(0); return null; })
                .when(blockerServo).setPosition(anyDouble());
        when(blockerServo.getPosition()).thenAnswer(call -> blocker);
        register("BlockerServo", blockerServo);

        CRServoImplEx leftTurret = mock(CRServoImplEx.class, withSettings().stubOnly());
        doAnswer(call -> { turretPower = call.getArgument(0); return null; })
                .when(leftTurret).setPower(anyDouble());
        register("LTurretServo", leftTurret);
        register("RTurretServo", mock(CRServoImplEx.class, withSettings().stubOnly()));
        register("TurretServoEncoder1", encoder(3.2633));
        register("TurretServoEncoder2", encoder(3.3));
        DigitalChannel sensor = mock(DigitalChannel.class, withSettings().stubOnly());
        when(sensor.getState()).thenAnswer(call -> balls >= CAPACITY);
        when(sensor.getMode()).thenReturn(DigitalChannel.Mode.INPUT);
        register("IntakeDistanceSensor", sensor);

        register(new SimHardwareMechanism() {
            @Override public void update(double seconds) { updateMechanisms(seconds); }
            @Override public void reset() { resetMechanisms(); }
        });
        resetMechanisms();
    }

    private DcMotorImplEx nextMotor(String name, DcMotorEx motor) {
        DcMotorImplEx adapter = mock(DcMotorImplEx.class,
                withSettings().stubOnly().defaultAnswer(delegatesTo(motor)));
        nextMotors.put(name, adapter);
        return adapter;
    }

    @Override public HardwareDevice get(String name) {
        // NextFTC uses the untyped lookup and casts to the concrete SDK class.
        DcMotorImplEx motor = nextMotors.get(name);
        return motor == null ? super.get(name) : motor;
    }

    private ServoImplEx servo() {
        ServoImplEx servo = mock(ServoImplEx.class, withSettings().stubOnly());
        when(servo.getPwmRange()).thenReturn(PwmControl.PwmRange.defaultRange);
        return servo;
    }

    private AnalogInput encoder(double maxVoltage) {
        AnalogInput encoder = mock(AnalogInput.class, withSettings().stubOnly());
        when(encoder.getVoltage()).thenAnswer(call -> {
            // Keep the initial sample away from the voltage wrap boundary.
            double turns = 0.5 + turretAngle / (2 * Math.PI);
            return (turns - Math.floor(turns)) * maxVoltage;
        });
        return encoder;
    }

    private void resetMechanisms() {
        drive.setPosition(TELEOP_START);
        turretPower = 0;
        turretAngle = 0;
        blocker = 0.24;
        feedTime = 0;
        balls = CAPACITY;
        transferEncoderTicks = 0;
        shots = movingShots = hits = 0;
        projectiles.clear();
    }

    private void updateMechanisms(double seconds) {
        turretAngle += turretPower * 4.5 * seconds;
        boolean feeds = intake.getPower() > 0.2 && transfer.getPower() > 0.2;
        if (!feeds) {
            feedTime = 0;
        } else {
            feedTime += seconds;
            if (blocker > 0.35 && balls > 0 && flywheel.getRPM() > 1400 && feedTime >= 0.20) {
                balls--;
                feedTime = 0;
                launch();
            } else if (blocker <= 0.35 && balls < CAPACITY && feedTime >= 0.35) {
                balls++;
                transferEncoderTicks += 8192 / 3;
                feedTime = 0;
            }
        }
        updateProjectiles(seconds);
        Logger.recordOutput("Biobuzz/Balls loaded", balls);
        Logger.recordOutput("Biobuzz/Turret angle (degrees)", Math.toDegrees(turretAngle));
        Logger.recordOutput("Biobuzz/Flywheel RPM", flywheel.getRPM());
        Logger.recordOutput("Biobuzz/Shots", shots);
        Logger.recordOutput("Biobuzz/Moving shots", movingShots);
        Logger.recordOutput("Biobuzz/Hive hits", hits);
    }

    private void launch() {
        MotionVector pose = drive.getPosition();
        MotionVector velocity = drive.getVelocity();
        double offsetX = TURRET_OFFSET * Math.cos(pose.theta);
        double offsetY = TURRET_OFFSET * Math.sin(pose.theta);
        // The turret encoder measures positive angles clockwise relative to the robot.
        double bearing = pose.theta - turretAngle;
        double vx = velocity.x - velocity.theta * offsetY + PROJECTILE_SPEED * Math.cos(bearing);
        double vy = velocity.y + velocity.theta * offsetX + PROJECTILE_SPEED * Math.sin(bearing);
        projectiles.add(new Projectile(pose.x + offsetX, pose.y + offsetY, vx, vy));
        shots++;
        if (Math.hypot(velocity.x, velocity.y) > 1 || Math.abs(velocity.theta) > 0.1) movingShots++;
    }

    private void updateProjectiles(double seconds) {
        for (Iterator<Projectile> iterator = projectiles.iterator(); iterator.hasNext();) {
            Projectile ball = iterator.next();
            ball.x += ball.vx * seconds;
            ball.y += ball.vy * seconds;
            ball.age += seconds;
            for (HivePosition hive : HivePosition.values()) {
                if (Math.hypot(ball.x - hive.getPose().x(), ball.y - hive.getPose().y()) <= HIVE_RADIUS) {
                    hits++;
                    ball.age = 2;
                    break;
                }
            }
            if (ball.age >= 2) iterator.remove();
        }
        Pose2d[] poses = new Pose2d[projectiles.size()];
        for (int i = 0; i < poses.length; i++) {
            Projectile ball = projectiles.get(i);
            poses[i] = new MotionVector(ball.x, ball.y, Math.atan2(ball.vy, ball.vx)).toFtcCoords().toWPIPose();
        }
        Logger.recordOutput("Biobuzz/Projectiles (FTC meters)", poses);
    }

    private static final class Projectile {
        double x, y, age;
        final double vx, vy;

        Projectile(double x, double y, double vx, double vy) {
            this.x = x;
            this.y = y;
            this.vx = vx;
            this.vy = vy;
        }
    }
}
