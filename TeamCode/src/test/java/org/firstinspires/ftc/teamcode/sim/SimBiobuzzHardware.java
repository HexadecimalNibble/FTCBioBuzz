package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DigitalChannelController;
import com.qualcomm.robotcore.hardware.DigitalChannelImpl;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;
import com.qualcomm.robotcore.util.LastKnown;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.hardware.devices.SimVoltageSensor;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimDrivetrainMotor;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.HivePosition;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.LongSupplier;

import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

final class SimBiobuzzHardware extends SimHardwareMap {
    static final double PROJECTILE_SPEED = 130.0; // Approximate horizontal speed in inches/s.
    private static final MotionVector TELEOP_START = new MotionVector(34, 35, 0);
    private static final int CAPACITY = 3;
    static final double REFERENCE_SHOT_RPM = 2300.0;
    private static final double MIN_LAUNCH_RPM = 1400;
    private static final double TURRET_OFFSET = -28.0 / 25.4;
    private static final double HIVE_RADIUS = 4.0;
    private static final double PLANAR_FLIGHT_SECONDS = 2.0;
    // Nominal planar field targets in Pedro inches. Keep these independent of Shooter's aim settings.
    private static final Map<HivePosition, Vector2D> HIVE_CENTERS = hiveCenters();
    private static final double FIELD_SIZE_INCHES = 141.5;
    // Approximate pickup window around the center of the front intake.
    private static final double INTAKE_HALF_WIDTH_INCHES = 4.5;
    private static final double INTAKE_REACH_INCHES = 2.25;
    private static final double EJECT_ROLLOUT_INCHES = 6.0;
    private static final double BLOCKER_CLOSED_POSITION = 0.24;
    private static final double BLOCKER_OPEN_POSITION = 0.43;
    private static final double BLOCKER_CLEARANCE_POSITION = 0.35;
    private static final double DEFAULT_BLOCKER_TRAVEL_SECONDS = 0.08;

    private static final double MAX_PHYSICS_STEP_SECONDS = 0.005;
    private static final double MAX_CATCH_UP_SECONDS = 30.0;

    final SimulatedMecanum drive;
    final BiobuzzSimPinpoint pinpoint;
    final SimMotor flywheel;
    final SimMotor intake;
    final SimMotor transfer;
    private final SimVoltageSensor battery;
    private final LongSupplier nanoTime;
    private final double flywheelShotDropRpm;
    private final Map<String, Wheel> wheels = new LinkedHashMap<>();
    private final List<Runnable> stopMechanismMotors = new ArrayList<>();
    private Long lastUpdateNanos;
    private Long disabledSinceNanos;
    private double deltaTime;
    private double droppedPhysicsSeconds;
    private double physicsElapsedSeconds;
    private final List<Projectile> projectiles = new ArrayList<>();
    private final Map<HivePosition, Integer> hiveHits = new EnumMap<>(HivePosition.class);
    private final Map<HivePosition, Integer> movingHiveHits = new EnumMap<>(HivePosition.class);
    private SimBallisticShot ballisticShot;
    private final List<Vector2D> startingFieldBalls = new ArrayList<>();
    private final List<Vector2D> fieldBalls = new ArrayList<>();
    private final ServoChannel leftTurret = new ServoChannel(0.5);
    private final ServoChannel rightTurret = new ServoChannel(0.5);
    private final ServoChannel blockerServo = new ServoChannel(BLOCKER_CLOSED_POSITION);
    private final ServoControllerEx servoHub;
    private final ServoControllerEx controlHubServos;
    private final DigitalChannelController intakeDigitalController;
    private DigitalChannel.Mode intakeDigitalMode = DigitalChannel.Mode.INPUT;
    private boolean intakeDigitalOutput;
    private long runNumber;
    double turretAngle;
    private Double turretEncoderOverrideVolts;
    private Double flywheelEncoderOverrideTicksPerSecond;
    double physicalBlocker = BLOCKER_CLOSED_POSITION;
    private double blockerRate = (BLOCKER_OPEN_POSITION - BLOCKER_CLOSED_POSITION) / DEFAULT_BLOCKER_TRAVEL_SECONDS;
    private double fullSpeedFeedSeconds;
    private FeedAction transitAction = FeedAction.NONE;
    private int offeredBalls;
    private int balls;
    private int transferCounterPassages;
    int shots;
    int movingShots;
    int hits;

    SimBiobuzzHardware() {
        this(Double.parseDouble(System.getProperty("biobuzz.simBatteryVoltage", "13.0")),
                configuredShotDrop());
        configureBlockerTravel();
        String disconnected = System.getProperty("biobuzz.simDisconnectedDriveMotors", "").trim();
        if (!disconnected.isEmpty()) {
            for (String name : disconnected.split(",", -1)) {
                Wheel wheel = wheels.get(name.trim());
                if (wheel == null) {
                    throw new IllegalArgumentException("Unknown disconnected drive motor: " + name + ". Use " + wheels.keySet());
                }
                wheel.connected = false;
                wheel.applyOutputs();
            }
        }
    }

    SimBiobuzzHardware(double voltage) {
        this(voltage, 0);
    }

    SimBiobuzzHardware(double voltage, double flywheelShotDropRpm) {
        this(voltage, flywheelShotDropRpm, System::nanoTime);
    }

    SimBiobuzzHardware(double voltage, double flywheelShotDropRpm, LongSupplier nanoTime) {
        this(() -> voltage, flywheelShotDropRpm, nanoTime);
    }

    static SimBiobuzzHardware withVoltageSource(DoubleSupplier voltage) {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware(voltage, configuredShotDrop(), System::nanoTime);
        hardware.configureBlockerTravel();
        return hardware;
    }

    private void configureBlockerTravel() {
        double seconds = Double.parseDouble(System.getProperty("biobuzz.simBlockerTravelSeconds",
                Double.toString(DEFAULT_BLOCKER_TRAVEL_SECONDS)));
        double rate = (BLOCKER_OPEN_POSITION - BLOCKER_CLOSED_POSITION) / seconds;
        if (!(seconds > 0) || !Double.isFinite(seconds) || !Double.isFinite(rate)) {
            throw new IllegalArgumentException("Simulated blocker travel time must be positive and finite");
        }
        blockerRate = rate;
    }
    private static double configuredShotDrop() {
        return Double.parseDouble(System.getProperty("biobuzz.simFlywheelShotDropRpm", "0.0"));
    }

    private SimBiobuzzHardware(DoubleSupplier voltage, double flywheelShotDropRpm, LongSupplier nanoTime) {
        double firstVoltage = voltage.getAsDouble();
        if (!Double.isFinite(firstVoltage) || firstVoltage <= 0.0) {
            throw new IllegalArgumentException("Simulated battery voltage must be positive and finite");
        }
        if (!Double.isFinite(flywheelShotDropRpm) || flywheelShotDropRpm < 0.0) {
            throw new IllegalArgumentException("Simulated flywheel shot drop must be nonnegative and finite");
        }
        this.flywheelShotDropRpm = flywheelShotDropRpm;
        this.nanoTime = nanoTime;
        battery = register("voltageSensor", new SimVoltageSensor() {
            @Override public double getVoltage() { return voltage.getAsDouble(); }
        });
        SimMecanumConfig config = new SimMecanumConfig();
        // These names describe the wired robot independently of the controller configuration.
        autoCreateDevices = false;
        config.frontLeftMotorName = "LFMotor";
        config.frontRightMotorName = "RFMotor";
        config.backLeftMotorName = "LBMotor";
        config.backRightMotorName = "RBMotor";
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
        // Snapshot the existing drivetrain characterization as a plant estimate.
        // Changes to the follower's controller settings must not change the simulated robot.
        config.foresightConfig = new ForesightConfig(plant -> {
            plant.maxAchievableForwardVelocity.set(82.11643127807221);
            plant.maxAchievableStrafeVelocity.set(66.56272146391163);
            plant.naturalForwardDeceleration.set(20.09351875966161);
            plant.naturalStrafeDeceleration.set(51.66804366986948);
            plant.linearBrakeCoefficients.set(Matrix.diag(0.07517376464816927, 0.03147821428888475));
            plant.quadraticBrakeCoefficients.set(Matrix.diag(0.002062426834583176, 0.002476571084943919));
            plant.headingBrakeCoefficients.set(Vector2D.cartesian(0.023593325693593965, 0.011811599300684057));
        });

        drive = register(new SimulatedMecanum(config));
        pinpoint = register("pinpoint", new BiobuzzSimPinpoint(drive, nanoTime));
        flywheel = registerMotor("ShooterMotor1", 2, new SimMotor(6000, 28, battery) {
            @Override public double getVelocity() {
                return flywheelEncoderOverrideTicksPerSecond == null
                        ? super.getVelocity() : flywheelEncoderOverrideTicksPerSecond;
            }
        });
        intake = registerMotor("IntakeMotor", 0, new SimMotor(2000, battery));
        transfer = registerMotor("TransferMotor", 1, new SimMotor(2000, battery));
        // The left-front motor channel reads the transfer encoder, independently of wheel motion.
        registerWheel(config.frontLeftMotorName, 0, -1, this::transferEncoderPosition);
        registerWheel(config.backLeftMotorName, 1, -1, () -> 0);
        registerWheel(config.frontRightMotorName, 2, 1, () -> 0);
        registerWheel(config.backRightMotorName, 3, 1, () -> 0);
        servoHub = servoController(new ServoChannel(0), blockerServo,
                new ServoChannel(0), new ServoChannel(0), rightTurret, leftTurret);
        controlHubServos = servoController(new ServoChannel(0), new ServoChannel(0),
                new ServoChannel(0), new ServoChannel(0), new ServoChannel(0), new ServoChannel(0));
        register("FlowerIntakeServo", positionalServo(servoHub, 0));
        register("BlockerServo", positionalServo(servoHub, 1));
        register("HoodServo", positionalServo(servoHub, 2));
        register("BackLED", positionalServo(controlHubServos, 5));
        register("RTurretServo", continuousServo(servoHub, 4));
        register("LTurretServo", continuousServo(servoHub, 5));
        AnalogInputController analogController = mock(AnalogInputController.class, withSettings().stubOnly());
        when(analogController.getMaxAnalogInputVoltage()).thenReturn(3.3);
        when(analogController.getAnalogInputVoltage(0)).thenAnswer(call ->
                turretEncoderOverrideVolts == null ? turretEncoderVoltage(3.2633) : turretEncoderOverrideVolts);
        when(analogController.getAnalogInputVoltage(1)).thenAnswer(call -> turretEncoderVoltage(3.3));
        when(analogController.getManufacturer()).thenReturn(HardwareDevice.Manufacturer.Lynx);
        when(analogController.getConnectionInfo()).thenReturn("Simulated Control Hub");
        register("TurretServoEncoder1", turretEncoder(analogController, 0));
        register("TurretServoEncoder2", turretEncoder(analogController, 1));
        intakeDigitalController = intakeDigitalController(0);
        register("IntakeDistanceSensor", new DigitalChannelImpl(intakeDigitalController, 0) {
            @Override public String getDeviceName() { return "Simulated intake digital input"; }
        });

        drive.setPosition(TELEOP_START);
        balls = CAPACITY;
        pinpoint.update();
    }

    void prepareOpMode(boolean autonomous) {
        prepareOpModeAt(autonomous, nanoTime.getAsLong());
    }

    void prepareOpModeAt(boolean autonomous, long now) {
        if (disabledSinceNanos != null) {
            // FTCodeSim stops ticking the hardware between OpModes. Advance only
            // neutral physics before the next OpMode reads its first sensor samples.
            double idleSeconds = Math.max(0, (now - disabledSinceNanos) * 1e-9);
            advanceDisabledPhysics(Math.min(idleSeconds, MAX_CATCH_UP_SECONDS));
            disabledSinceNanos = null;
        }
        lastUpdateNanos = now;
        // The FTC OpMode manager resets hub configuration before resetting individual SDK devices.
        servoHub.resetDeviceConfigurationForOpMode();
        controlHubServos.resetDeviceConfigurationForOpMode();
        intakeDigitalController.resetDeviceConfigurationForOpMode();
        for (Servo servo : getAll(Servo.class)) servo.resetDeviceConfigurationForOpMode();
        for (CRServo servo : getAll(CRServo.class)) servo.resetDeviceConfigurationForOpMode();
        pinpoint.allowAutoPlacement(autonomous);
        runNumber++;
        if (autonomous) {
            // A new autonomous scenario will place the robot at its selected start.
            MotionVector fieldPose = drive.getPosition();
            drive.reset();
            for (Wheel wheel : wheels.values()) {
                wheel.clearCommand();
                wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
            drive.setPosition(fieldPose);
            balls = CAPACITY;
            offeredBalls = 0;
            projectiles.clear();
            resetFieldBalls();
            fullSpeedFeedSeconds = 0;
            transitAction = FeedAction.NONE;
        }
        shots = movingShots = hits = 0;
        hiveHits.clear();
        movingHiveHits.clear();
        droppedPhysicsSeconds = 0;
        physicsElapsedSeconds = 0;
        Logger.recordOutput("Biobuzz/Disconnected drive motors", wheels.entrySet().stream()
                .filter(entry -> !entry.getValue().connected).map(Map.Entry::getKey).toArray(String[]::new));
    }

    @Override public void reset() {
        resetAt(nanoTime.getAsLong());
    }

    void resetAt(long now) {
        // Reset controls without clearing position, momentum, or encoder travel.
        for (Wheel wheel : wheels.values()) wheel.clearCommand();
        for (Runnable stop : stopMechanismMotors) stop.run();
        servoHub.pwmDisable();
        controlHubServos.pwmDisable();
        lastUpdateNanos = null;
        deltaTime = 0;
        if (disabledSinceNanos == null) disabledSinceNanos = now;
        pinpoint.allowAutoPlacement(false);
    }

    @Override public double getVoltage() { return battery.getVoltage(); }

    double blockerCommand() { return blockerServo.outputPosition(); }

    void overrideTurretEncoder(Double volts) { turretEncoderOverrideVolts = volts; }

    void overrideFlywheelEncoder(Double ticksPerSecond) { flywheelEncoderOverrideTicksPerSecond = ticksPerSecond; }

    void offerIntakeBall() {
        offeredBalls++;
    }

    void configureBallisticShots(SimBallisticShot calibration) {
        ballisticShot = calibration;
    }

    void configureFieldBalls(String layout) {
        List<Vector2D> positions = new ArrayList<>();
        if (!layout.trim().isEmpty()) {
            for (String coordinate : layout.split(";", -1)) {
                String[] axes = coordinate.split(",", -1);
                if (axes.length != 2) throw new IllegalArgumentException("Expected a field ball as x,y: " + coordinate);
                double x = Double.parseDouble(axes[0]);
                double y = Double.parseDouble(axes[1]);
                if (!insideField(x) || !insideField(y)) {
                    throw new IllegalArgumentException("Field ball outside the field: " + coordinate);
                }
                positions.add(Vector2D.cartesian(x, y));
            }
        }
        startingFieldBalls.clear();
        startingFieldBalls.addAll(positions);
        resetFieldBalls();
    }

    private void resetFieldBalls() {
        fieldBalls.clear();
        fieldBalls.addAll(startingFieldBalls);
    }

    private static boolean insideField(double coordinate) {
        return coordinate >= 0 && coordinate <= FIELD_SIZE_INCHES;
    }

    int ballsLoaded() {
        return balls;
    }

    int hitsAt(HivePosition cell) {
        return hiveHits.getOrDefault(cell, 0);
    }

    int movingHitsAt(HivePosition cell) {
        return movingHiveHits.getOrDefault(cell, 0);
    }

    @Override public void update() {
        updateAt(nanoTime.getAsLong());
    }

    void updateAt(long now) {
        double elapsed = lastUpdateNanos == null ? 0 : Math.max(0, (now - lastUpdateNanos) * 1e-9);
        lastUpdateNanos = now;
        deltaTime = Math.min(elapsed, MAX_CATCH_UP_SECONDS);
        droppedPhysicsSeconds += elapsed - deltaTime;
        advancePhysics(deltaTime);
        Logger.recordOutput("Biobuzz/Dropped physics time (seconds)", droppedPhysicsSeconds);
        Logger.recordOutput("Biobuzz/Battery voltage", getVoltage());
    }

    @Override public double getDeltaTime() { return deltaTime; }

    void advancePhysics(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0) {
            throw new IllegalArgumentException("Physics duration must be nonnegative and finite");
        }
        int steps = Math.max(1, (int) Math.ceil(seconds / MAX_PHYSICS_STEP_SECONDS));
        double step = seconds / steps;
        for (int i = 0; i < steps; i++) {
            advancePhysicsStep(step);
        }
        logMechanisms();
        logFieldBalls();
    }

    private void advanceDisabledPhysics(double seconds) {
        while (seconds > 0 && hasMotion()) {
            double step = Math.min(seconds, MAX_PHYSICS_STEP_SECONDS);
            advancePhysicsStep(step);
            seconds -= step;
        }
    }

    private boolean hasMotion() {
        MotionVector velocity = drive.getVelocity();
        return velocity.x != 0 || velocity.y != 0 || velocity.theta != 0
                || flywheel.getRPM() != 0 || intake.getRPM() != 0 || transfer.getRPM() != 0
                || (blockerServo.enabled && physicalBlocker != blockerCommand()) || !projectiles.isEmpty();
    }

    private void advancePhysicsStep(double seconds) {
        boolean gateOpen = physicalBlocker > BLOCKER_CLEARANCE_POSITION;
        boolean targetOpen = blockerCommand() > BLOCKER_CLEARANCE_POSITION;
        if (blockerServo.enabled && gateOpen != targetOpen) {
            double timeToCross = Math.abs(physicalBlocker - BLOCKER_CLEARANCE_POSITION) / blockerRate;
            if (timeToCross <= seconds) {
                if (timeToCross > 0) advancePlant(timeToCross, gateOpen);
                physicalBlocker = BLOCKER_CLEARANCE_POSITION;
                if (seconds > timeToCross) advancePlant(seconds - timeToCross, targetOpen);
                return;
            }
        }
        advancePlant(seconds, gateOpen);
    }

    private void advancePlant(double seconds, boolean gateOpen) {
        double intakeStart = intake.getRawRevolutions();
        double transferStart = transfer.getRawRevolutions();
        intake.update(seconds);
        transfer.update(seconds);
        // Convert signed shaft turns to equivalent travel time at nominal speed.
        double intakeTravel = (intake.getRawRevolutions() - intakeStart) * 60 / intake.getMaxRPM();
        double transferTravel = (transfer.getRawRevolutions() - transferStart) * 60 / transfer.getMaxRPM();
        FeedAction action = feedAction(intakeTravel, transferTravel, gateOpen);
        double travel = Math.min(Math.abs(intakeTravel), Math.abs(transferTravel));
        if (action == FeedAction.SHOOT) {
            // Approximate release within this interval using its average travel rate.
            advanceShooting(seconds, travel / seconds);
            return;
        }

        boolean needsPickup = action == FeedAction.COLLECT && offeredBalls == 0;
        MotionVector start = needsPickup ? drive.getPosition() : null;
        // A projectile that lands during this step cannot be swept as if it were already on the ground.
        int groundedBalls = needsPickup ? fieldBalls.size() : 0;
        advanceBodies(seconds);
        if (needsPickup) {
            double contact = captureFieldBall(start, groundedBalls);
            if (!Double.isFinite(contact)) return;
            travel *= 1 - contact;
        }
        advanceTransfer(action, travel);
    }

    private void advanceBodies(double seconds) {
        flywheel.update(seconds);
        drive.update(seconds);
        physicsElapsedSeconds += seconds;
        // Both shafts drive one turret. Reverse shaft rotation matches a positive encoder angle.
        // Equal effort from the two servos preserves the nominal speed of the model.
        double combinedTurretPower = -(leftTurret.shaftPower() + rightTurret.shaftPower()) / 2.0;
        turretAngle += combinedTurretPower * 4.5 * seconds;
        updateProjectiles(seconds);
        if (blockerServo.enabled) {
            double target = blockerCommand();
            double travel = target - physicalBlocker;
            double step = blockerRate * seconds;
            physicalBlocker = Math.abs(travel) <= step ? target : physicalBlocker + Math.copySign(step, travel);
        }
    }

    private void advanceShooting(double seconds, double feedRate) {
        while (seconds > 0 && balls > 0 && flywheel.getRPM() > MIN_LAUNCH_RPM) {
            beginTransit(FeedAction.SHOOT);
            double travelRemaining = Math.max(0, FeedAction.SHOOT.fullSpeedSeconds - fullSpeedFeedSeconds);
            double timeToRelease = travelRemaining / feedRate;
            double step = Math.min(seconds, timeToRelease);
            advanceBodies(step);
            seconds -= step;
            if (flywheel.getRPM() <= MIN_LAUNCH_RPM) break;
            if (step < timeToRelease) {
                fullSpeedFeedSeconds += step * feedRate;
                break;
            }

            balls--;
            fullSpeedFeedSeconds = 0;
            launch();
        }
        if (seconds > 0) advanceBodies(seconds);
    }

    private int transferEncoderPosition() {
        return (int) Math.round(transferCounterPassages * (8192.0 / 3));
    }

    private void registerWheel(String name, int port, int mountingSign, IntSupplier encoderPosition) {
        SimDrivetrainMotor physical = get(SimDrivetrainMotor.class, name);
        Wheel wheel = new Wheel(physical, mountingSign, encoderPosition);
        DcMotorControllerEx controller = mock(DcMotorControllerEx.class, withSettings().stubOnly());
        doAnswer(call -> {
            wheel.setPower(call.getArgument(1));
            return null;
        }).when(controller).setMotorPower(eq(port), anyDouble());
        when(controller.getMotorPower(port)).thenAnswer(call -> wheel.getPower());
        doAnswer(call -> {
            wheel.setEnabled(true);
            return null;
        }).when(controller).setMotorEnable(port);
        doAnswer(call -> {
            wheel.setEnabled(false);
            return null;
        }).when(controller).setMotorDisable(port);
        when(controller.isMotorEnabled(port)).thenAnswer(call -> wheel.enabled);
        doAnswer(call -> {
            wheel.setMode(call.getArgument(1));
            return null;
        }).when(controller).setMotorMode(eq(port), any(DcMotor.RunMode.class));
        when(controller.getMotorMode(port)).thenAnswer(call -> wheel.mode);
        when(controller.getMotorCurrentPosition(port)).thenAnswer(call -> wheel.getEncoderPosition());
        doAnswer(call -> {
            wheel.setZeroPowerBehavior(call.getArgument(1));
            return null;
        }).when(controller).setMotorZeroPowerBehavior(eq(port), any(DcMotor.ZeroPowerBehavior.class));
        when(controller.getMotorZeroPowerBehavior(port)).thenAnswer(call -> wheel.zeroPowerBehavior);
        doAnswer(call -> {
            wheel.motorType = call.getArgument(1);
            return null;
        }).when(controller).setMotorType(eq(port), any(MotorConfigurationType.class));
        when(controller.getMotorType(port)).thenAnswer(call -> wheel.motorType);
        when(controller.getManufacturer()).thenReturn(physical.getManufacturer());
        when(controller.getConnectionInfo()).thenReturn(physical.getConnectionInfo());
        wheel.sdk = new DcMotorImplEx(controller, port, DcMotorSimple.Direction.FORWARD, wheel.motorType) {
            @Override public String getDeviceName() { return physical.getDeviceName(); }
        };
        wheels.put(name, wheel);
        register(name, wheel.sdk);
    }

    private static final class Wheel {
        final SimDrivetrainMotor physical;
        final int mountingSign;
        final IntSupplier encoderPosition;
        final LastKnown<Double> lastPower = new LastKnown<>();
        MotorConfigurationType motorType = new MotorConfigurationType();
        DcMotorImplEx sdk;
        DcMotor.RunMode mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        DcMotor.ZeroPowerBehavior zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT;
        boolean enabled = true;
        boolean connected = true;
        double commandedPower;
        int encoderZero;

        Wheel(SimDrivetrainMotor physical, int mountingSign, IntSupplier encoderPosition) {
            this.physical = physical;
            this.mountingSign = mountingSign;
            this.encoderPosition = encoderPosition;
        }

        void setPower(double power) {
            double clipped = clipPower(power);
            if (!lastPower.updateValue(clipped)) return;
            commandedPower = clipped;
            if (mode != DcMotor.RunMode.STOP_AND_RESET_ENCODER) setEnabled(true);
        }

        double getPower() {
            if (mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER && lastPower.getValue() == null) {
                commandedPower = 0;
            }
            lastPower.updateValue(commandedPower);
            return commandedPower;
        }

        void setEnabled(boolean enabled) {
            this.enabled = enabled;
            applyOutputs();
        }

        void setMode(DcMotor.RunMode next) {
            if (mode == next) return;
            if (next == DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
                encoderZero = encoderPosition.getAsInt();
                mode = next;
                lastPower.setValue(commandedPower);
                applyOutputs();
            } else if (next == DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                mode = next;
                setEnabled(true);
            }
        }

        int getEncoderPosition() {
            return encoderPosition.getAsInt() - encoderZero;
        }

        void applyOutputs() {
            boolean outputAvailable = enabled && connected;
            physical.setPower(outputAvailable && mode != DcMotor.RunMode.STOP_AND_RESET_ENCODER
                    ? commandedPower * mountingSign : 0);
            physical.setZeroPowerBehavior(outputAvailable ? zeroPowerBehavior : DcMotor.ZeroPowerBehavior.FLOAT);
        }

        void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
            if (behavior == DcMotor.ZeroPowerBehavior.UNKNOWN) return;
            zeroPowerBehavior = behavior;
            applyOutputs();
        }

        void clearCommand() {
            commandedPower = 0;
            lastPower.invalidate();
            applyOutputs();
            sdk.setDirection(DcMotorSimple.Direction.FORWARD);
        }
    }

    private SimMotor registerMotor(String name, int port, SimMotor motor) {
        // Keep the FTC direction and encoder conversions on the SDK side of the controller.
        DcMotorControllerEx controller = mock(DcMotorControllerEx.class, withSettings().stubOnly());
        LastKnown<Double> lastPower = new LastKnown<>();
        doAnswer(call -> {
            double power = clipPower(call.getArgument(1));
            // Lynx sends fresh power commands and then enables the channel. A cached repeat is a no-op.
            boolean newCommand = lastPower.updateValue(power) || power != motor.getPower();
            motor.setPower(power);
            if (newCommand && motor.getMode() != DcMotor.RunMode.STOP_AND_RESET_ENCODER) motor.setMotorEnable();
            return null;
        }).when(controller).setMotorPower(eq(port), anyDouble());
        when(controller.getMotorPower(port)).thenAnswer(call -> {
            double power = motor.getPower();
            lastPower.updateValue(power);
            return power;
        });
        doAnswer(call -> {
            motor.setMotorEnable();
            return null;
        }).when(controller).setMotorEnable(port);
        doAnswer(call -> {
            motor.setMotorDisable();
            return null;
        }).when(controller).setMotorDisable(port);
        when(controller.isMotorEnabled(port)).thenAnswer(call -> motor.isMotorEnabled());
        doAnswer(call -> {
            motor.setMode(call.getArgument(1));
            return null;
        }).when(controller).setMotorMode(eq(port), any(DcMotor.RunMode.class));
        when(controller.getMotorMode(port)).thenAnswer(call -> motor.getMode());
        doAnswer(call -> {
            motor.setZeroPowerBehavior(call.getArgument(1));
            return null;
        }).when(controller).setMotorZeroPowerBehavior(eq(port), any(DcMotor.ZeroPowerBehavior.class));
        when(controller.getMotorZeroPowerBehavior(port)).thenAnswer(call -> motor.getZeroPowerBehavior());
        doAnswer(call -> {
            motor.setTargetPositionTolerance(call.getArgument(2));
            motor.setTargetPosition(call.getArgument(1));
            return null;
        }).when(controller).setMotorTargetPosition(eq(port), anyInt(), anyInt());
        when(controller.getMotorTargetPosition(port)).thenAnswer(call -> motor.getTargetPosition());
        when(controller.isBusy(port)).thenAnswer(call -> motor.isBusy());
        when(controller.getMotorCurrentPosition(port)).thenAnswer(call -> motor.getCurrentPosition());
        when(controller.getMotorVelocity(port)).thenAnswer(call -> motor.getVelocity());
        when(controller.getMotorVelocity(eq(port), any(AngleUnit.class)))
                .thenAnswer(call -> motor.getVelocity(call.getArgument(1)));
        when(controller.getMotorCurrent(eq(port), any(CurrentUnit.class)))
                .thenAnswer(call -> motor.getCurrent(call.getArgument(1)));
        when(controller.getMotorCurrentAlert(eq(port), any(CurrentUnit.class)))
                .thenAnswer(call -> motor.getCurrentAlert(call.getArgument(1)));
        doAnswer(call -> {
            motor.setCurrentAlert(call.getArgument(1), call.getArgument(2));
            return null;
        }).when(controller).setMotorCurrentAlert(eq(port), anyDouble(), any(CurrentUnit.class));
        when(controller.isMotorOverCurrent(port)).thenAnswer(call -> motor.isOverCurrent());
        doAnswer(call -> {
            motor.setMotorType(call.getArgument(1));
            return null;
        }).when(controller).setMotorType(eq(port), any(MotorConfigurationType.class));
        when(controller.getMotorType(port)).thenAnswer(call -> motor.getMotorType());
        when(controller.getManufacturer()).thenReturn(motor.getManufacturer());
        when(controller.getConnectionInfo()).thenReturn(motor.getConnectionInfo());

        DcMotorImplEx adapter = new DcMotorImplEx(controller, port, DcMotorSimple.Direction.FORWARD,
                motor.getMotorType()) {
            @Override public String getDeviceName() { return motor.getDeviceName(); }
        };
        stopMechanismMotors.add(() -> {
            motor.setPower(0);
            adapter.setDirection(DcMotorSimple.Direction.FORWARD);
            lastPower.invalidate();
        });
        register(name, adapter);
        return motor;
    }

    private static double clipPower(double power) {
        return Double.isFinite(power) ? Math.max(-1, Math.min(1, power)) : 0;
    }

    private static ServoImplEx positionalServo(ServoControllerEx controller, int port) {
        return new ServoImplEx(controller, port, new ServoConfigurationType()) {
            @Override public String getDeviceName() { return "Simulated position servo"; }
        };
    }

    private static CRServoImplEx continuousServo(ServoControllerEx controller, int port) {
        return new CRServoImplEx(controller, port, new ServoConfigurationType()) {
            @Override public String getDeviceName() { return "Simulated continuous servo"; }
        };
    }

    private static ServoControllerEx servoController(ServoChannel... channels) {
        ServoControllerEx controller = mock(ServoControllerEx.class, withSettings().stubOnly());
        doAnswer(call -> {
            channels[call.<Integer>getArgument(0)].setPosition(call.getArgument(1));
            return null;
        }).when(controller).setServoPosition(anyInt(), anyDouble());
        when(controller.getServoPosition(anyInt()))
                .thenAnswer(call -> channels[call.<Integer>getArgument(0)].commandedPosition());
        doAnswer(call -> {
            channels[call.<Integer>getArgument(0)].setPulseWidth(call.getArgument(1));
            return null;
        }).when(controller).setPulseWidth(anyInt(), anyDouble());
        when(controller.getPulseWidth(anyInt())).thenAnswer(call -> channels[call.<Integer>getArgument(0)].pulseWidth);
        doAnswer(call -> {
            channels[call.<Integer>getArgument(0)].range = call.getArgument(1);
            return null;
        }).when(controller).setServoPwmRange(anyInt(), any(PwmControl.PwmRange.class));
        when(controller.getServoPwmRange(anyInt())).thenAnswer(call -> channels[call.<Integer>getArgument(0)].range);
        doAnswer(call -> {
            channels[call.<Integer>getArgument(0)].enabled = true;
            return null;
        }).when(controller).setServoPwmEnable(anyInt());
        doAnswer(call -> {
            channels[call.<Integer>getArgument(0)].enabled = false;
            return null;
        }).when(controller).setServoPwmDisable(anyInt());
        when(controller.isServoPwmEnabled(anyInt()))
                .thenAnswer(call -> channels[call.<Integer>getArgument(0)].enabled);
        doAnswer(call -> {
            for (ServoChannel channel : channels) channel.enabled = true;
            return null;
        }).when(controller).pwmEnable();
        doAnswer(call -> {
            for (ServoChannel channel : channels) channel.enabled = false;
            return null;
        }).when(controller).pwmDisable();
        doAnswer(call -> {
            for (ServoChannel channel : channels) channel.range = PwmControl.PwmRange.defaultRange;
            controller.pwmDisable();
            return null;
        }).when(controller).resetDeviceConfigurationForOpMode();
        when(controller.getPwmStatus()).thenAnswer(call -> {
            boolean enabled = channels[0].enabled;
            for (ServoChannel channel : channels) {
                if (channel.enabled != enabled) return ServoController.PwmStatus.MIXED;
            }
            return enabled ? ServoController.PwmStatus.ENABLED : ServoController.PwmStatus.DISABLED;
        });
        when(controller.getConnectionInfo()).thenReturn("Simulated servo controller");
        return controller;
    }

    private static final class ServoChannel {
        private static final PwmControl.PwmRange REFERENCE_RANGE = PwmControl.PwmRange.defaultRange;
        PwmControl.PwmRange range = REFERENCE_RANGE;
        double pulseWidth;
        boolean enabled;

        ServoChannel(double initialPosition) {
            setPosition(initialPosition);
            enabled = false;
        }

        void setPosition(double position) {
            setPulseWidth(range.usPulseLower + position * (range.usPulseUpper - range.usPulseLower));
        }

        void setPulseWidth(double width) {
            if (!Double.isFinite(width)) throw new IllegalArgumentException("Invalid simulated servo pulse width");
            pulseWidth = width;
            enabled = true;
        }

        double commandedPosition() { return positionIn(range); }

        // Mechanism geometry is calibrated against the stock range, even if the SDK command is rescaled.
        double outputPosition() { return positionIn(REFERENCE_RANGE); }

        double shaftPower() { return enabled ? outputPosition() * 2 - 1 : 0; }

        private double positionIn(PwmControl.PwmRange limits) {
            double position = (pulseWidth - limits.usPulseLower) / (limits.usPulseUpper - limits.usPulseLower);
            return Math.max(0, Math.min(1, position));
        }
    }

    private DigitalChannelController intakeDigitalController(int port) {
        DigitalChannelController controller = mock(DigitalChannelController.class, withSettings().stubOnly());
        when(controller.getDigitalChannelMode(port)).thenAnswer(call -> intakeDigitalMode);
        when(controller.getDigitalChannelState(port)).thenAnswer(call ->
                intakeDigitalMode == DigitalChannel.Mode.OUTPUT ? intakeDigitalOutput : balls >= CAPACITY);
        doAnswer(call -> {
            DigitalChannel.Mode mode = call.getArgument(1);
            if (intakeDigitalMode == DigitalChannel.Mode.INPUT && mode == DigitalChannel.Mode.OUTPUT) {
                intakeDigitalOutput = false;
            }
            intakeDigitalMode = mode;
            return null;
        }).when(controller).setDigitalChannelMode(eq(port), any(DigitalChannel.Mode.class));
        doAnswer(call -> {
            DigitalChannelController.Mode mode = call.getArgument(1);
            controller.setDigitalChannelMode(port, mode.migrate());
            return null;
        }).when(controller).setDigitalChannelMode(eq(port), any(DigitalChannelController.Mode.class));
        doAnswer(call -> {
            if (intakeDigitalMode == DigitalChannel.Mode.OUTPUT) intakeDigitalOutput = call.getArgument(1);
            return null;
        }).when(controller).setDigitalChannelState(eq(port), anyBoolean());
        doAnswer(call -> {
            controller.setDigitalChannelMode(port, DigitalChannel.Mode.INPUT);
            return null;
        }).when(controller).resetDeviceConfigurationForOpMode();
        when(controller.getManufacturer()).thenReturn(HardwareDevice.Manufacturer.Lynx);
        when(controller.getConnectionInfo()).thenReturn("Simulated Control Hub");
        return controller;
    }

    private static AnalogInput turretEncoder(AnalogInputController controller, int port) {
        return new AnalogInput(controller, port) {
            @Override public String getDeviceName() { return "Simulated turret analog encoder"; }
        };
    }

    private double turretEncoderVoltage(double encoderPeakVoltage) {
        // Keep the initial sample away from the voltage wrap boundary.
        double turns = 0.5 + turretAngle / (2 * Math.PI);
        double volts = (turns - Math.floor(turns)) * encoderPeakVoltage;
        return Math.round(volts * 1000) * 0.001;
    }

    private void beginTransit(FeedAction action) {
        if (action == transitAction) return;
        fullSpeedFeedSeconds = 0;
        transitAction = action;
    }

    private void advanceTransfer(FeedAction action, double travel) {
        if (action == FeedAction.NONE) return;
        beginTransit(action);
        fullSpeedFeedSeconds += travel;
        if (fullSpeedFeedSeconds < action.fullSpeedSeconds) return;
        fullSpeedFeedSeconds -= action.fullSpeedSeconds;
        if (action == FeedAction.COLLECT) {
            offeredBalls--;
            balls++;
            transferCounterPassages++;
            if (offeredBalls == 0 || balls >= CAPACITY) fullSpeedFeedSeconds = 0;
        } else {
            balls--;
            transferCounterPassages--;
            placeEjectedBall();
            if (balls == 0) fullSpeedFeedSeconds = 0;
        }
    }

    private void logMechanisms() {
        logProjectiles();
        Logger.recordOutput("Biobuzz/Balls loaded", balls);
        Logger.recordOutput("Biobuzz/Turret angle (degrees)", Math.toDegrees(turretAngle));
        Logger.recordOutput("Biobuzz/Flywheel RPM", flywheel.getRPM());
        Logger.recordOutput("Biobuzz/Blocker command", blockerCommand());
        Logger.recordOutput("Biobuzz/Blocker PWM enabled", blockerServo.enabled);
        Logger.recordOutput("Biobuzz/Blocker position", physicalBlocker);
        Logger.recordOutput("Biobuzz/Shots", shots);
        Logger.recordOutput("Biobuzz/Moving shots", movingShots);
        Logger.recordOutput("Biobuzz/Hive hits", hits);
        for (HivePosition cell : HIVE_CENTERS.keySet()) {
            Logger.recordOutput("Biobuzz/Hits by cell/" + cell.name(), hitsAt(cell));
            Logger.recordOutput("Biobuzz/Moving hits by cell/" + cell.name(), movingHitsAt(cell));
        }
    }

    private FeedAction feedAction(double intakeTravel, double transferTravel, boolean gateOpen) {
        if (!intake.isMotorEnabled() || !transfer.isMotorEnabled()) return FeedAction.NONE;
        if (Math.abs(intake.getPower()) <= 0.2 || Math.abs(transfer.getPower()) <= 0.2) {
            return FeedAction.NONE;
        }
        if (intakeTravel < 0 && transferTravel < 0 && balls > 0) return FeedAction.EJECT;
        if (intakeTravel <= 0 || transferTravel <= 0) return FeedAction.NONE;
        if (gateOpen) return balls > 0 ? FeedAction.SHOOT : FeedAction.NONE;
        return balls < CAPACITY ? FeedAction.COLLECT : FeedAction.NONE;
    }

    private double captureFieldBall(MotionVector start, int groundedBalls) {
        if (groundedBalls == 0) return Double.POSITIVE_INFINITY;
        MotionVector end = drive.getPosition();
        double startCos = Math.cos(start.theta);
        double startSin = Math.sin(start.theta);
        double endCos = Math.cos(end.theta);
        double endSin = Math.sin(end.theta);
        double front = BioBuzzConstants.INSTANCE.getRobotLength() / 2;
        double firstContact = Double.POSITIVE_INFINITY;
        int capturedBall = -1;
        for (int i = 0; i < groundedBalls; i++) {
            Vector2D ball = fieldBalls.get(i);
            double startX = ball.x() - start.x;
            double startY = ball.y() - start.y;
            double endX = ball.x() - end.x;
            double endY = ball.y() - end.y;
            double contact = intakeContactFraction(
                    startX * startCos + startY * startSin - front,
                    endX * endCos + endY * endSin - front,
                    -startX * startSin + startY * startCos,
                    -endX * endSin + endY * endCos);
            if (contact < firstContact) {
                capturedBall = i;
                firstContact = contact;
            }
        }
        if (capturedBall >= 0) {
            fieldBalls.remove(capturedBall);
            offeredBalls++;
        }
        return firstContact;
    }

    private static double intakeContactFraction(double forwardStart, double forwardEnd,
                                                double lateralStart, double lateralEnd) {
        // Interpolate the ball's relative position over the step and clip to the intake rectangle.
        double entry = Math.max(0, Math.max(
                axisEntryFraction(forwardStart, forwardEnd, INTAKE_REACH_INCHES),
                axisEntryFraction(lateralStart, lateralEnd, INTAKE_HALF_WIDTH_INCHES)));
        // Entry when tracing the same segment backwards gives each axis's forward exit.
        double exit = Math.min(1, 1 - Math.max(
                axisEntryFraction(forwardEnd, forwardStart, INTAKE_REACH_INCHES),
                axisEntryFraction(lateralEnd, lateralStart, INTAKE_HALF_WIDTH_INCHES)));
        return entry <= exit ? entry : Double.POSITIVE_INFINITY;
    }

    private static double axisEntryFraction(double start, double end, double halfWidth) {
        if (end == start) return Math.abs(start) <= halfWidth ? 0 : Double.POSITIVE_INFINITY;
        double edge = end > start ? -halfWidth : halfWidth;
        return (edge - start) / (end - start);
    }

    private void placeEjectedBall() {
        MotionVector pose = drive.getPosition();
        // Use an estimated resting point beyond the intake mouth.
        double distance = BioBuzzConstants.INSTANCE.getRobotLength() / 2 + EJECT_ROLLOUT_INCHES;
        double x = clampToField(pose.x + distance * Math.cos(pose.theta));
        double y = clampToField(pose.y + distance * Math.sin(pose.theta));
        fieldBalls.add(Vector2D.cartesian(x, y));
    }

    private static double clampToField(double coordinate) {
        return Math.max(0, Math.min(FIELD_SIZE_INCHES, coordinate));
    }

    private void logFieldBalls() {
        Pose2d[] poses = new Pose2d[fieldBalls.size()];
        for (int i = 0; i < poses.length; i++) {
            Vector2D ball = fieldBalls.get(i);
            poses[i] = new MotionVector(ball.x(), ball.y(), 0).toFtcCoords().toWPIPose();
        }
        Logger.recordOutput("Biobuzz/Field balls (FTC meters)", poses);
    }

    private enum FeedAction {
        NONE(0), SHOOT(0.20), COLLECT(0.35), EJECT(0.35);

        final double fullSpeedSeconds;

        FeedAction(double fullSpeedSeconds) { this.fullSpeedSeconds = fullSpeedSeconds; }
    }

    private static Map<HivePosition, Vector2D> hiveCenters() {
        Map<HivePosition, Vector2D> centers = new EnumMap<>(HivePosition.class);
        centers.put(HivePosition.RedAudience, Vector2D.cartesian(58, 54));
        centers.put(HivePosition.RedNonAudience, Vector2D.cartesian(58, 86));
        centers.put(HivePosition.BlueAudience, Vector2D.cartesian(84, 54));
        centers.put(HivePosition.BlueNonAudience, Vector2D.cartesian(84, 86));
        return centers;
    }

    private void launch() {
        MotionVector pose = drive.getPosition();
        MotionVector velocity = drive.getVelocity();
        double offsetX = TURRET_OFFSET * Math.cos(pose.theta);
        double offsetY = TURRET_OFFSET * Math.sin(pose.theta);
        // The turret encoder measures positive angles clockwise relative to the robot.
        double bearing = pose.theta - turretAngle;
        double rpmBeforeShot = flywheel.getRPM();
        double referenceSpeed = ballisticShot == null ? PROJECTILE_SPEED : ballisticShot.referenceSpeed;
        double referenceRpm = ballisticShot == null ? REFERENCE_SHOT_RPM : ballisticShot.referenceRpm;
        double launchSpeed = referenceSpeed * (rpmBeforeShot / referenceRpm);
        double vx = velocity.x - velocity.theta * offsetY + launchSpeed * Math.cos(bearing);
        double vy = velocity.y + velocity.theta * offsetX + launchSpeed * Math.sin(bearing);
        boolean moving = Math.hypot(velocity.x, velocity.y) > 1 || Math.abs(velocity.theta) > 0.1;
        SimBallisticShot.Flight flight = ballisticShot == null ? null : ballisticShot.launch(launchSpeed);
        double releaseX = pose.x + offsetX;
        double releaseY = pose.y + offsetY;
        projectiles.add(new Projectile(releaseX, releaseY, vx, vy, runNumber, moving, flight));
        if (Logger.isRunning()) {
            // Number releases so two balls in the same RLOG frame keep separate measurements.
            String key = "Biobuzz/Shot releases/" + (shots + 1) + "/";
            Logger.recordOutput(key + "Plant release time since INIT (seconds)", physicsElapsedSeconds);
            Logger.recordOutput(key + "Release X (Pedro inches)", releaseX);
            Logger.recordOutput(key + "Release Y (Pedro inches)", releaseY);
            Logger.recordOutput(key + "Release pose (FTC meters)",
                    new MotionVector(releaseX, releaseY, bearing).toFtcCoords().toWPIPose());
            Logger.recordOutput(key + "Launch bearing (degrees)", Math.IEEEremainder(Math.toDegrees(bearing), 360));
            Logger.recordOutput(key + "Chassis VX (inches per second)", velocity.x);
            Logger.recordOutput(key + "Chassis VY (inches per second)", velocity.y);
            Logger.recordOutput(key + "Chassis omega (radians per second)", velocity.theta);
            Logger.recordOutput(key + "Pivot offset X (Pedro inches)", offsetX);
            Logger.recordOutput(key + "Pivot offset Y (Pedro inches)", offsetY);
            Logger.recordOutput(key + "Flywheel RPM before release", rpmBeforeShot);
            Logger.recordOutput(key + "Horizontal launch speed (inches per second)", launchSpeed);
            Logger.recordOutput(key + "Ball VX (inches per second)", vx);
            Logger.recordOutput(key + "Ball VY (inches per second)", vy);
            if (flight != null) {
                Logger.recordOutput(key + "Release height (inches)", flight.heightAt(0));
            }
        }
        if (flywheelShotDropRpm > 0) {
            FlywheelState.setRpm(flywheel, Math.max(0.0, rpmBeforeShot - flywheelShotDropRpm));
        }
        shots++;
        if (moving) movingShots++;
    }

    private static final class FlywheelState {
        private static final Field RPM;

        static {
            // FTCodeSim 0.3.1-beta has no shaft impulse API. Apply the load to its physical
            // speed so the existing encoder, current, and recovery use one shared state.
            try {
                RPM = SimMotor.class.getDeclaredField("rpm");
                RPM.setAccessible(true);
            } catch (ReflectiveOperationException failure) {
                throw new IllegalStateException("FTCodeSim's shaft state changed. Update the flywheel load adapter.", failure);
            }
        }

        static void setRpm(SimMotor flywheel, double rpm) {
            try {
                RPM.setDouble(flywheel, rpm);
            } catch (IllegalAccessException failure) {
                throw new IllegalStateException("Cannot apply load to the FTCodeSim flywheel.", failure);
            }
        }
    }

    private void updateProjectiles(double seconds) {
        for (Iterator<Projectile> iterator = projectiles.iterator(); iterator.hasNext();) {
            Projectile ball = iterator.next();
            double previousAge = ball.age;
            double elapsed = ball.flight == null ? Math.min(seconds, PLANAR_FLIGHT_SECONDS - previousAge) : seconds;
            double startX = ball.x;
            double startY = ball.y;
            double travelX = ball.vx * elapsed;
            double travelY = ball.vy * elapsed;
            ball.x += travelX;
            ball.y += travelY;
            ball.age += elapsed;

            if (ball.flight == null) {
                if (recordFirstHit(ball, startX, startY, travelX, travelY) || ball.age >= PLANAR_FLIGHT_SECONDS) {
                    iterator.remove();
                }
                continue;
            }

            double openingTime = ball.flight.openingTime;
            if (previousAge < openingTime && openingTime <= ball.age) {
                double toOpening = openingTime - previousAge;
                if (recordFirstHit(ball, startX + ball.vx * toOpening, startY + ball.vy * toOpening, 0, 0)) {
                    iterator.remove();
                    continue;
                }
            }
            if (ball.age >= ball.flight.landingTime) {
                double pastGround = ball.age - ball.flight.landingTime;
                double x = ball.x - ball.vx * pastGround;
                double y = ball.y - ball.vy * pastGround;
                if (insideField(x) && insideField(y)) fieldBalls.add(Vector2D.cartesian(x, y));
                iterator.remove();
            } else if (!insideField(ball.x) || !insideField(ball.y)) {
                iterator.remove();
            }
        }
    }

    private boolean recordFirstHit(Projectile ball, double x, double y, double travelX, double travelY) {
        double length = Math.hypot(travelX, travelY);
        double unitX = length == 0 ? 0 : travelX / length;
        double unitY = length == 0 ? 0 : travelY / length;
        HivePosition firstCell = null;
        double firstContact = Double.POSITIVE_INFINITY;
        for (Map.Entry<HivePosition, Vector2D> cell : HIVE_CENTERS.entrySet()) {
            Vector2D target = cell.getValue();
            double contact = cellEntryDistance(target.x() - x, target.y() - y, unitX, unitY);
            if (contact <= length && contact < firstContact) {
                firstContact = contact;
                firstCell = cell.getKey();
            }
        }
        if (firstCell == null) return false;
        if (ball.launchRun == runNumber) {
            hits++;
            hiveHits.merge(firstCell, 1, Integer::sum);
            if (ball.launchedWhileMoving) movingHiveHits.merge(firstCell, 1, Integer::sum);
        }
        return true;
    }

    private static double cellEntryDistance(double toCenterX, double toCenterY, double unitX, double unitY) {
        double radiusSquared = HIVE_RADIUS * HIVE_RADIUS;
        if (toCenterX * toCenterX + toCenterY * toCenterY <= radiusSquared) return 0;
        double along = toCenterX * unitX + toCenterY * unitY;
        double across = toCenterX * unitY - toCenterY * unitX;
        double acrossSquared = across * across;
        if (along <= 0 || acrossSquared > radiusSquared) return Double.POSITIVE_INFINITY;
        return along - Math.sqrt(radiusSquared - acrossSquared);
    }

    private void logProjectiles() {
        Pose2d[] poses = new Pose2d[projectiles.size()];
        List<Pose3d> arcs = ballisticShot == null ? null : new ArrayList<>();
        for (int i = 0; i < poses.length; i++) {
            Projectile ball = projectiles.get(i);
            Pose2d pose = new MotionVector(ball.x, ball.y, Math.atan2(ball.vy, ball.vx)).toFtcCoords().toWPIPose();
            poses[i] = pose;
            if (arcs != null && ball.flight != null) {
                arcs.add(new Pose3d(pose.getX(), pose.getY(), ball.flight.heightAt(ball.age) * 0.0254,
                        new Rotation3d(0, 0, pose.getRotation().getRadians())));
            }
        }
        Logger.recordOutput("Biobuzz/Projectiles (FTC meters)", poses);
        if (arcs != null) {
            Logger.recordOutput("Biobuzz/Projectile arcs (FTC meters)", Pose3d.struct, arcs.toArray(new Pose3d[0]));
        }
    }

    private static final class Projectile {
        double x, y, age;
        final double vx, vy;
        final long launchRun;
        final boolean launchedWhileMoving;
        final SimBallisticShot.Flight flight;

        Projectile(double x, double y, double vx, double vy, long launchRun, boolean launchedWhileMoving,
                   SimBallisticShot.Flight flight) {
            this.x = x;
            this.y = y;
            this.vx = vx;
            this.vy = vy;
            this.launchRun = launchRun;
            this.launchedWhileMoving = launchedWhileMoving;
            this.flight = flight;
        }
    }
}
