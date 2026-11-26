package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;

class TimedMecanum extends Mecanum {
    private final ParkTiming timing;

    TimedMecanum(HardwareMap hardware, MecanumConfig config, ParkTiming timing) {
        super(hardware, config);
        this.timing = timing;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (timing == null || !timing.active()) {
            super.drive(powers, manual);
            return;
        }
        long start = System.nanoTime();
        super.drive(powers, manual);
        timing.drive(System.nanoTime() - start);
    }
}
