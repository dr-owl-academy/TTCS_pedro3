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

public class Constants {
    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftBack");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightBack");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        // Match the Pedro 2 default used by this robot in TeleOp.
        c.manualBrakeMode.set(false);
    });

    public static final PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        c.xPodOffset.set(-4.1);  // Forward pod's lateral offset
        c.yPodOffset.set(-7.5);  // Strafe pod's forward/back offset
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    });

    public static final ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Foresight AutoTune results for the Traffic Cones drivetrain.
        Controller primaryTranslationalForward = Controller.proportional(0.26268877109902145);
        Controller secondaryTranslationalForward = Controller.proportional(0.09705648174785071);
        Controller primaryTranslationalLateral = Controller.proportional(0.3977031268398548);
        Controller secondaryTranslationalLateral = Controller.proportional(0.14694067854406018);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward)
                .put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral)
                .put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.018556811375448776));
        c.brake.set(Controller.proportionalFeedforward(0.015773289669131458));

        c.headingFeedback.set(Controller.proportional(2.1808527167908003));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04753773255534724, 0.006673094075141026));

        c.linearBrakeCoefficients.set(Matrix.diag(0.07759581134237532, 0.07010881513196135));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015218196468862843, 0.0014121872883393323));

        c.maxAchievableForwardVelocity.set(55.58301323004457);
        c.maxAchievableStrafeVelocity.set(45.010736749634354);
        c.naturalForwardDeceleration.set(40.18809962374617);
        c.naturalStrafeDeceleration.set(64.11731671710456);

        // Path-end settings from the existing robot configuration.
        c.parametricTConstraint.set(0.01);  // End threshold at t = 0.99
        c.timeoutConstraint.set(1.0);       // Milliseconds after reaching the threshold
    });

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    // Also support the factory name used in Pedro 3 Quickstart examples.
    public static Follower create(HardwareMap hardwareMap) {
        return createFollower(hardwareMap);
    }
}