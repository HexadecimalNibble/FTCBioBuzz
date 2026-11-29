package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.StopActions;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;

class TimedMecanum extends Mecanum {
    private final ParkTiming timing;
    private final CheckedPinpointLocalizer localizer;
    private final Runnable[] emergencyStops;
    private boolean stoppedForInvalidPose;

    TimedMecanum(HardwareMap hardware, MecanumConfig config, ParkTiming timing,
                 CheckedPinpointLocalizer localizer) {
        super(hardware, config);
        this.timing = timing;
        this.localizer = localizer;
        emergencyStops = new Runnable[] {
                zeroPower(hardware.get(DcMotorEx.class, config.frontLeftName.get())),
                zeroPower(hardware.get(DcMotorEx.class, config.frontRightName.get())),
                zeroPower(hardware.get(DcMotorEx.class, config.backLeftName.get())),
                zeroPower(hardware.get(DcMotorEx.class, config.backRightName.get()))
        };
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (!localizer.poseUsable()) {
            if (!stoppedForInvalidPose) stop(true);
            stoppedForInvalidPose = true;
            return;
        }
        stoppedForInvalidPose = false;
        if (timing == null || !timing.active()) {
            super.drive(powers, manual);
            return;
        }
        long start = System.nanoTime();
        super.drive(powers, manual);
        timing.drive(System.nanoTime() - start);
    }

    @Override
    public void stop(boolean brake) {
        try {
            super.stop(brake);
        } catch (RuntimeException | Error failure) {
            // Pedro stops on the first failed write and may already have cached its desired power.
            StopActions.runAfterFailure(failure, emergencyStops);
        }
    }

    private static Runnable zeroPower(DcMotorEx motor) {
        return () -> motor.setPower(0);
    }
}
