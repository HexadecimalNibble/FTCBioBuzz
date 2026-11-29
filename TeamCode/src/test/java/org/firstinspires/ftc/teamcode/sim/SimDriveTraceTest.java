package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.pedro.procedures.AccelerationMeasurementOpMode;
import org.junit.Test;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Locale;

import static org.junit.Assume.assumeTrue;

public final class SimDriveTraceTest {
    @Test public void exportAccelerationMeasurementProfiles() throws IOException {
        assumeTrue(Boolean.getBoolean("biobuzz.exportDriveTrace"));
        Path output = Paths.get(System.getProperty("biobuzz.driveTraceDirectory"));
        Files.createDirectories(output);
        export(output.resolve("forward.csv"), "Forward (+X)", true);
        export(output.resolve("strafe.csv"), "Strafe left (+Y)", false);
    }

    private void export(Path output, String axis, boolean forward) throws IOException {
        SimBiobuzzHardware hardware = new SimBiobuzzHardware();
        // Give each full-power characterization run clearance in the simulated field.
        hardware.drive.setPosition(new MotionVector(14, 14, 0));
        Follower follower = PedroConstants.create(hardware);
        follower.setPose(Pose.zero());
        double power = AccelerationMeasurementOpMode.TEST_POWER;
        DrivePowers command = forward ? new DrivePowers(power, 0, 0) : new DrivePowers(0, power, 0);
        follower.drivetrain.drive(command, false);
        double duration = AccelerationMeasurementOpMode.TEST_DURATION_SECONDS;
        int samples = (int) Math.ceil(duration / 0.01);
        double step = duration / samples;
        try (BufferedWriter csv = Files.newBufferedWriter(output)) {
            csv.write("record_type,elapsed_seconds,axis,velocity_inches_per_second,battery_voltage\n");
            for (int index = 0; index <= samples; index++) {
                if (index > 0) hardware.advancePhysics(step);
                follower.localizer.update();
                double velocity = forward ? follower.localizer.twist().toVector2D().x()
                        : follower.localizer.twist().toVector2D().y();
                csv.write(String.format(Locale.ROOT, "sample,%.9f,%s,%.9f,%.3f%n",
                        index * step, axis, velocity, hardware.getVoltage()));
            }
        } finally {
            follower.drivetrain.stop();
        }
    }
}
