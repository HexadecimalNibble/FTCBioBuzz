package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;

class TimedMecanum extends Mecanum {
    private final ParkTiming timing;
    private final CheckedPinpointLocalizer localizer;
    private boolean stoppedForInvalidPose;

    TimedMecanum(HardwareMap hardware, MecanumConfig config, ParkTiming timing,
                 CheckedPinpointLocalizer localizer) {
        super(hardware, config);
        this.timing = timing;
        this.localizer = localizer;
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
}
