package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;
import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.codeblooded.ftcodesim.input.DefaultKeybinds;
import org.codeblooded.ftcodesim.input.Keys;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.Auto;
import org.firstinspires.ftc.teamcode.opmodes.Teleop;
import org.firstinspires.ftc.teamcode.robot.BiobuzzRobot;

import java.lang.reflect.Field;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/** Binds NextFTC's robot and hooks to FTCodeSim's iterative FTC lifecycle. */
public abstract class SimNextOpMode extends OpMode {
    private static final Field ACTIVE_GAMEPAD_1 = field("activeGamepad1");
    private static final Field ACTIVE_GAMEPAD_2 = field("activeGamepad2");
    private static final Field ACTIVE_TELEMETRY = field("activeTelemetry");
    private static final Field ACTIVE_HARDWARE = field("activeHardwareMap");
    private static final Field HOOKS = field("hooks");
    private static volatile Set<Integer> shooterKeys = Collections.emptySet();

    BiobuzzRobot robot;
    NextOpMode mode;
    private List<OpModeHook> hooks = Collections.emptyList();
    private ControllerInput driverInput;
    private ControllerInput shooterInput;
    private boolean started;
    private boolean supplyKeyHeld;

    protected abstract NextOpMode create(BiobuzzRobot robot);

    @Override
    @SuppressWarnings("unchecked")
    public final void init() {
        if (hardwareMap instanceof SimBiobuzzHardware) {
            ((SimBiobuzzHardware) hardwareMap).prepareOpMode(this instanceof AutonomousMode);
        }
        FtcEventLoop eventLoop = mock(FtcEventLoop.class);
        OpModeManagerImpl manager = mock(OpModeManagerImpl.class);
        when(eventLoop.getOpModeManager()).thenReturn(manager);
        when(manager.getHardwareMap()).thenReturn(hardwareMap);
        // The event loop callback stores the FTC context, which NextFTC requires to be non-null.
        RobotController.INSTANCE.onCreateEventLoop(mock(android.content.Context.class), eventLoop);
        shooterKeys = Collections.emptySet();
        driverInput = new ControllerInput();
        shooterInput = new ControllerInput();
        bind(gamepad1, gamepad2, new DriverTelemetry(telemetry), hardwareMap);
        try {
            robot = new BiobuzzRobot();
            mode = create(robot);
            hooks = (List<OpModeHook>) HOOKS.get(mode);
            hooks.forEach(hook -> hook.afterConstruction(mode));
        } catch (ReflectiveOperationException e) {
            abort(e);
            throw new IllegalStateException("Could not bind NextFTC lifecycle hooks", e);
        } catch (RuntimeException | Error e) {
            abort(e);
            throw e;
        }
    }

    @Override
    public final void init_loop() {
        try {
            advancePhysicsBeforeCommands();
            expireStaleControllers();
            hooks.forEach(OpModeHook::beforeDisabled);
            mode.disabledPeriodic();
            hooks.forEach(OpModeHook::afterDisabled);
        } catch (RuntimeException | Error e) {
            abort(e);
            throw e;
        }
    }

    @Override
    public final void start() {
        try {
            advancePhysicsBeforeCommands();
            expireStaleControllers();
            if (hardwareMap instanceof SimBiobuzzHardware) {
                ((SimBiobuzzHardware) hardwareMap).pinpoint.allowAutoPlacement(false);
            }
            hooks.forEach(OpModeHook::beforeStart);
            mode.start();
            started = true;
            hooks.forEach(OpModeHook::afterStart);
        } catch (RuntimeException | Error e) {
            abort(e);
            throw e;
        }
    }

    @Override
    public final void loop() {
        try {
            advancePhysicsBeforeCommands();
            expireStaleControllers();
            hooks.forEach(OpModeHook::beforePeriodic);
            Set<Integer> keys = shooterKeys;
            boolean supplyPressed = keys.contains(Keys.B);
            if (supplyPressed && !supplyKeyHeld && hardwareMap instanceof SimBiobuzzHardware) {
                ((SimBiobuzzHardware) hardwareMap).offerIntakeBall();
            }
            supplyKeyHeld = supplyPressed;
            if (mode instanceof Teleop) {
                loopTeleop(keys);
            } else {
                runPeriodic();
            }
        } catch (RuntimeException | Error e) {
            abort(e);
            throw e;
        }
    }

    private void advancePhysicsBeforeCommands() {
        // FTCodeSim updates the map during each loop's idle time. A busy loop
        // can leave elapsed time under the old commands before the next callback.
        if (hardwareMap instanceof SimBiobuzzHardware) {
            ((SimBiobuzzHardware) hardwareMap).update();
        }
    }

    private void expireStaleControllers() {
        long now = System.nanoTime();
        driverInput.expire(gamepad1, now);
        shooterInput.expire(gamepad2, now);
    }

    private static final class ControllerInput {
        // The Driver Station sends connected controllers every 25 ms.
        private static final long STALE_FRAME_NS = 150_000_000L;
        private long lastTimestamp;
        private long lastFrameAt;

        void expire(Gamepad gamepad, long now) {
            long timestamp = gamepad.timestamp;
            // Keyboard frames have a zero timestamp and only change on key edges.
            if (timestamp != lastTimestamp) {
                lastTimestamp = timestamp;
                lastFrameAt = now;
            } else if (timestamp != 0 && now - lastFrameAt >= STALE_FRAME_NS) {
                gamepad.reset();
            }
        }
    }

    private void loopTeleop(Set<Integer> keys) {
        boolean triangle = gamepad2.triangle;
        boolean cross = gamepad2.cross;
        boolean square = gamepad2.square;
        boolean circle = gamepad2.circle;
        boolean touchpad = gamepad2.touchpad;
        gamepad2.triangle = triangle || keys.contains(Keys.R);
        gamepad2.cross = cross || keys.contains(Keys.F);
        gamepad2.square = square || keys.contains(Keys.G) || keys.contains(Keys.H);
        gamepad2.circle = circle || keys.contains(Keys.H);
        gamepad2.touchpad = touchpad || keys.contains(Keys.T);
        try {
            runPeriodic();
        } finally {
            gamepad2.triangle = triangle;
            gamepad2.cross = cross;
            gamepad2.square = square;
            gamepad2.circle = circle;
            gamepad2.touchpad = touchpad;
        }
    }

    private void runPeriodic() {
        mode.periodic();
        hooks.forEach(OpModeHook::afterPeriodic);
    }

    @Override
    public final void stop() {
        try {
            try {
                if (!hooks.isEmpty()) advancePhysicsBeforeCommands();
            } finally {
                if (started) {
                    hooks.forEach(OpModeHook::beforeEnd);
                    mode.end();
                }
            }
        } finally {
            finishHooks();
        }
    }

    private void abort(Throwable failure) {
        // BoundNextOpMode skips beforeEnd() and end() if a lifecycle stage throws.
        try {
            finishHooks();
        } catch (RuntimeException | Error cleanupFailure) {
            failure.addSuppressed(cleanupFailure);
        }
    }

    private void finishHooks() {
        started = false;
        try {
            for (int i = hooks.size() - 1; i >= 0; i--) {
                try {
                    hooks.get(i).afterEnd();
                } catch (Throwable failure) {
                    failure.printStackTrace(System.err);
                }
            }
        } finally {
            hooks = Collections.emptyList();
            NextMotor.Companion.getMotorEventLoop().clear();
            try {
                RobotController.INSTANCE.onOpModePostStop(this);
            } finally {
                bind(null, null, null, null);
            }
        }
    }

    private static Field field(String name) {
        try {
            Field field = NextOpMode.class.getDeclaredField(name);
            field.setAccessible(true);
            return field;
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("NextFTC lifecycle field changed: " + name, e);
        }
    }

    private static void bind(Object gamepad1, Object gamepad2, Object telemetry, Object hardware) {
        try {
            ACTIVE_GAMEPAD_1.set(null, gamepad1);
            ACTIVE_GAMEPAD_2.set(null, gamepad2);
            ACTIVE_TELEMETRY.set(null, telemetry);
            ACTIVE_HARDWARE.set(null, hardware);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException("Could not bind NextFTC to FTCodeSim", e);
        }
    }

    static final class Keyboard extends DefaultKeybinds {
        @Override public byte[] getByteArray(Set<Integer> keys) {
            // FTCodeSim sends keyboard packets to gamepad 1. Keep shooter keys separate.
            shooterKeys = new HashSet<>(keys);
            return super.getByteArray(keys);
        }
    }

    private static final class DriverTelemetry extends SimTelemetry {
        private final Telemetry downstream;

        DriverTelemetry(Telemetry downstream) {
            this.downstream = downstream;
        }

        @Override public Line addLine(String line) { return downstream.addLine(line); }
        @Override public boolean update() { return downstream.update(); }

        @Override public Item addData(String label, Object value) {
            downstream.addLine(label + " " + value);
            return null;
        }

        @Override public Item addData(String label, String format, Object... values) {
            return addData(label, String.format(Locale.ROOT, format, values));
        }
    }

    @Autonomous(name = "Biobuzz Auto", group = "Competition")
    public static final class AutonomousMode extends SimNextOpMode {
        @Override protected NextOpMode create(BiobuzzRobot robot) { return new Auto(robot); }
    }

    @TeleOp(name = "Biobuzz Teleop", group = "Competition")
    public static final class TeleopMode extends SimNextOpMode {
        @Override protected NextOpMode create(BiobuzzRobot robot) {
            return new Teleop(robot);
        }
    }

}
