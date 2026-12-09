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
        // START OF TUNING BLOCK. Replace this block with your AutoTune results.
        // Prior robot measurements, in inches/sec and inches/sec squared.
        c.maxAchievableForwardVelocity.set(59.48893677718996);
        c.maxAchievableStrafeVelocity.set(48.325689360851385);
        c.naturalForwardDeceleration.set(42.958879733971486);
        c.naturalStrafeDeceleration.set(54.46770421754026);

        // Temporary controller and braking values from the Pedro 3 example.
        // Run Foresight AutoTune on the assembled 12.85 kg robot before using auto.
        c.forwardTranslational.set(Controller.piecewise(Controller.proportional(0.1))
                .put(2.5, Controller.proportional(0.3)));
        c.strafeTranslational.set(Controller.piecewise(Controller.proportional(0.1))
                .put(2.5, Controller.proportional(0.3)));
        c.headingFeedback.set(Controller.proportional(5.25872));
        c.coast.set(Controller.proportionalFeedforward(0.0109784));
        c.brake.set(Controller.proportionalFeedforward(0.0087316));

        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0564214, 0.00638295));
        c.linearBrakeCoefficients.set(Matrix.diag(0.106059, 0.0871915));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.00146640, 0.00138371));
        // END OF TUNING BLOCK.

        // Keep these two settings after pasting the AutoTune results.
        c.parametricTConstraint.set(0.01);  // End threshold at t = 0.99
        c.timeoutConstraint.set(1000.0);       // Milliseconds after reaching the threshold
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