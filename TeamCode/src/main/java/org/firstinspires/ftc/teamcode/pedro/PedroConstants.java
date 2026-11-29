package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.ftcbiobuzz.pedro.PedroNativeLibrary;
import org.firstinspires.ftc.teamcode.pathing.ParkTiming;

public class PedroConstants {
  public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
    c.frontLeftName.set("LFMotor");
    c.frontRightName.set("RFMotor");
    c.backLeftName.set("LBMotor");
    c.backRightName.set("RBMotor");
    c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
  });

  public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set("pinpoint");
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(2.703127523106853);
    c.yPodOffset.set(0.5665956707451287);
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
  });

  public static ForesightConfig foresightConfig = new ForesightConfig(
      c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.23146581635583954);
        Controller secondaryTranslationalForward = Controller.proportional(0.08552043426296112);
        Controller primaryTranslationalLateral = Controller.proportional(0.2873742798082907);
        Controller secondaryTranslationalLateral = Controller.proportional(0.10617711760698477);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.011619762987512458));
        c.brake.set(Controller.proportionalFeedforward(0.00987679853938559));

        c.headingFeedback.set(Controller.proportional(3.5794801980736644));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.023593325693593965, 0.011811599300684057));

        c.linearBrakeCoefficients.set(Matrix.diag(0.07517376464816927, 0.03147821428888475));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.002062426834583176, 0.002476571084943919));

        c.maxAchievableForwardVelocity.set(82.11643127807221);
        c.maxAchievableStrafeVelocity.set(66.56272146391163);
        c.naturalForwardDeceleration.set(20.09351875966161);
        c.naturalStrafeDeceleration.set(51.66804366986948);
      }
  );

  public static Follower create(HardwareMap h) {
    return create(h, false);
  }

  public static Follower create(HardwareMap h, boolean allowBlaze) {
    return create(h, allowBlaze, null);
  }

  public static Follower create(HardwareMap h, boolean allowBlaze, ParkTiming timing) {
    return create(h, allowBlaze, timing, false, localizerConfig);
  }

  public static Follower createForTeleop(HardwareMap h, boolean fastTeleop) {
    PinpointConfig configured = localizerConfig;
    PinpointConfig continuous = new PinpointConfig(c -> {
      c.name.set(configured.name.get());
      c.xPodOffset.set(configured.xPodOffset.get());
      c.yPodOffset.set(configured.yPodOffset.get());
      c.xPodDirection.set(configured.xPodDirection.get());
      c.yPodDirection.set(configured.yPodDirection.get());
      c.globalDistanceUnit.set(configured.globalDistanceUnit.get());
      c.offsetUnits.set(configured.offsetUnits.get());
      c.podType.set(configured.podType.get());
      c.ticksPerUnit.set(configured.ticksPerUnit.get());
      c.encoderResolutionUnit.set(configured.encoderResolutionUnit.get());
      // Use Pinpoint's live pose across OpModes, including while the robot is coasting.
      c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
    });
    return create(h, true, null, fastTeleop, continuous);
  }

  private static Follower create(HardwareMap h, boolean allowBlaze, ParkTiming timing,
                                 boolean fastTeleop, PinpointConfig pinpointConfig) {
    boolean onRobotController = h.appContext != null;
    if (onRobotController) {
      PedroNativeLibrary.setInstalledDirectory(h.appContext.getApplicationInfo().nativeLibraryDir);
    }
    PinpointLocalizer localizer = fastTeleop && onRobotController ? new FastPinpointLocalizer(h, pinpointConfig)
        : timing == null
        ? new PinpointLocalizer(h, pinpointConfig)
        : new PinpointLocalizer(h, pinpointConfig) {
            @Override public void update() {
              if (!timing.active()) {
                super.update();
                return;
              }
              long start = System.nanoTime();
              super.update();
              timing.pinpoint(System.nanoTime() - start);
            }
          };
    Mecanum drive = allowBlaze && onRobotController && BuildConfig.PEDRO_BLAZE
        ? new BlazeMecanum(h, drivetrainConfig, timing)
        : timing == null ? new Mecanum(h, drivetrainConfig) : new TimedMecanum(h, drivetrainConfig, timing);
    return new Follower(localizer, drive, new Foresight(foresightConfig));
  }

  public static void startBlaze(Follower follower) {
    if (follower.drivetrain instanceof BlazeMecanum) {
      ((BlazeMecanum) follower.drivetrain).startBlaze();
    }
  }

  public static void endBlaze(Follower follower) {
    if (follower.drivetrain instanceof BlazeMecanum) {
      ((BlazeMecanum) follower.drivetrain).endBlaze();
    }
  }
}
