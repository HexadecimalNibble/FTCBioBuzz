package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

public final class FastPinpointLocalizerTest {
    @Test public void transitionUsesLiveSdkPoseUntilTheFirstNativeSampleArrives() {
        FastPinpointLocalizer localizer = localizerAt(30, 20, 0.5);
        FastTeleop input = new FastTeleop(localizer);
        localizer.attach(input);
        input.applySnapshot(1);
        assertPose(localizer, 30, 20, 0.5);
        publish(input, 31, 20, 0.6, 4, 2, 1, 1);
        assertPose(localizer, 31, 20, 0.6);
        assertEquals(4.0, localizer.velocity().vx, 1e-9);
    }

    @Test public void staleNativeSamplesKeepPoseButDropVelocityUntilFreshDataReturns() {
        FastPinpointLocalizer localizer = localizerAt(30, 20, 0.5);
        FastTeleop input = new FastTeleop(localizer);
        localizer.attach(input);
        publish(input, 31, 21, 0.6, 4, 2, 1, 1);
        input.applySnapshot(1);
        assertPose(localizer, 31, 21, 0.6);
        assertFalse(localizer.poseUsable());
        assertEquals(0, localizer.velocity().vx, 1e-9);
        assertEquals(0, localizer.velocity().vy, 1e-9);
        assertEquals(0, localizer.velocity().omega, 1e-9);
        publish(input, 32, 22, 0.7, 5, 3, 2, 2);
        assertPose(localizer, 32, 22, 0.7);
        assertTrue(localizer.poseUsable());
        assertEquals(5.0, localizer.velocity().vx, 1e-9);
    }

    @Test public void explicitHeadingResetRotatesSubsequentNativeMotion() {
        FastPinpointLocalizer localizer = localizerAt(31, 20, 0);
        FastTeleop input = new FastTeleop(localizer);
        localizer.attach(input);
        publish(input, 31, 20, 0, 0, 0, 0, 1);
        localizer.setHeading(Math.PI / 2);
        publish(input, 33, 20, 0, 5, 0, 1, 2);
        assertPose(localizer, 31, 22, Math.PI / 2);
        assertEquals(0, localizer.velocity().vx, 1e-9);
        assertEquals(5, localizer.velocity().vy, 1e-9);
        assertEquals(1, localizer.velocity().omega, 1e-9);
    }

    @Test public void calibratedShotReceivesRpmOnlyWhileNativeFeedbackIsFresh() {
        FastPinpointLocalizer localizer = localizerAt(30, 20, 0.5);
        FastTeleop input = new FastTeleop(localizer);
        input.snapshot[8] = 2400.0 * (2 * Math.PI / 60);
        input.applySnapshot(1 | 4 | 8);
        assertEquals(2400.0, input.freshShooterRpm(), 1e-9);
        input.applySnapshot(1 | 4);
        assertTrue(Double.isNaN(input.freshShooterRpm()));
    }

    private static FastPinpointLocalizer localizerAt(double x, double y, double heading) {
        HardwareMap hardware = mock(HardwareMap.class);
        GoBildaPinpointDriver pinpoint = mock(GoBildaPinpointDriver.class);
        when(hardware.get(GoBildaPinpointDriver.class, "pinpoint")).thenReturn(pinpoint);
        when(pinpoint.getDeviceStatus()).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY);
        when(pinpoint.getPosX(DistanceUnit.INCH)).thenReturn(x);
        when(pinpoint.getPosY(DistanceUnit.INCH)).thenReturn(y);
        when(pinpoint.getHeading(AngleUnit.RADIANS)).thenReturn(heading);
        PinpointConfig config = new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.xPodOffset.set(0.0);
            c.yPodOffset.set(0.0);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        });
        return new FastPinpointLocalizer(hardware, config);
    }

    private static void publish(FastTeleop input, double x, double y, double heading,
                                double vx, double vy, double omega, long sequence) {
        double[] pose = {x, y, heading, vx, vy, omega, sequence};
        System.arraycopy(pose, 0, input.snapshot, 0, pose.length);
        input.applySnapshot(1 | 2);
    }

    private static void assertPose(FastPinpointLocalizer localizer, double x, double y, double heading) {
        Pose actual = localizer.pose();
        assertEquals(x, actual.x(), 1e-9);
        assertEquals(y, actual.y(), 1e-9);
        assertEquals(heading, actual.heading(), 1e-9);
    }
}
