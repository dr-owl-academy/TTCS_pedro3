
package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

public class YajatAutoAimer_Blue {

    // =========================================
    // HIVE SELECTION
    // =========================================

    public enum HiveSide {
        NEAR,
        FAR
    }

    public static HiveSide selectedHive = HiveSide.NEAR;

    private static boolean lastX = false;
    private static boolean lastY = false;

    // =========================================
    // BLUE HIVE COORDINATES
    // =========================================

    private static final double BLUE_AUDIENCE_X = 84.2;
    private static final double BLUE_AUDIENCE_Y = 59.8;

    private static final double BLUE_NON_AUDIENCE_X = 84.2;
    private static final double BLUE_NON_AUDIENCE_Y = 86.0;

    // =========================================
    // ROBOT AIMING SETTINGS
    // =========================================

    private static final double AIM_KP = 1.5;

    private static final double MAX_TURN_POWER = 0.6;

    private static final double AIM_TOLERANCE =
            Math.toRadians(2.0);

    // =========================================
    // TRACKING
    // =========================================

    private static double lastAimError = 0.0;
    private static double lastTurnPower = 0.0;

    // =========================================
    // GAMEPAD CONTROLS
    // =========================================

    public static void updateControls(Gamepad gamepad2) {

        // X = Near Hive
        if (gamepad2.x && !lastX) {
            selectedHive = HiveSide.NEAR;
        }

        // Y = Far Hive
        if (gamepad2.y && !lastY) {
            selectedHive = HiveSide.FAR;
        }

        lastX = gamepad2.x;
        lastY = gamepad2.y;
    }

    // =========================================
    // GET SELECTED HIVE
    // =========================================

    public static Pose getTargetHive() {

        double targetX;
        double targetY;

        if (selectedHive == HiveSide.NEAR) {

            targetX = BLUE_AUDIENCE_X;
            targetY = BLUE_AUDIENCE_Y;

        } else {

            targetX = BLUE_NON_AUDIENCE_X;
            targetY = BLUE_NON_AUDIENCE_Y;
        }

        return new Pose(targetX, targetY, 0);
    }

    // =========================================
    // NORMALIZE ANGLE
    // =========================================

    public static double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }

        return angle;
    }

    // =========================================
    // CALCULATE DESIRED ROBOT HEADING
    // =========================================

    public static double calculateAimHeading(Pose robotPose) {

        Pose targetHive = getTargetHive();

        double deltaX = targetHive.x() - robotPose.x();
        double deltaY = targetHive.y() - robotPose.y();

        return Math.atan2(deltaY, deltaX);
    }

    // =========================================
    // CALCULATE AIMING ERROR
    // =========================================

    public static double calculateAimAngle(Pose robotPose) {

        double desiredHeading = calculateAimHeading(robotPose);

        double robotHeading = robotPose.heading();

        return normalizeAngle(
                desiredHeading - robotHeading
        );
    }

    // =========================================
    // WHOLE ROBOT AUTO AIM
    // =========================================

    // Returns drivetrain turning power.
    // Positive = counterclockwise.
    // Negative = clockwise.

    public static double autoAim(Pose robotPose) {

        double error = calculateAimAngle(robotPose);

        lastAimError = Math.toDegrees(error);

        if (Math.abs(error) < AIM_TOLERANCE) {

            lastTurnPower = 0.0;

            return 0.0;
        }

        double turnPower = AIM_KP * error;

        turnPower = Math.max(
                -MAX_TURN_POWER,
                Math.min(MAX_TURN_POWER, turnPower)
        );

        lastTurnPower = turnPower;

        return turnPower;
    }

    // =========================================
    // CHECK IF ROBOT IS AIMED
    // =========================================

    public static boolean isAimed(Pose robotPose) {

        return Math.abs(calculateAimAngle(robotPose))
                < AIM_TOLERANCE;
    }

    // =========================================
    // TELEMETRY
    // =========================================

    public static String getSelectedHiveName() {

        if (selectedHive == HiveSide.NEAR) {
            return "Near Hive (Audience)";
        }

        return "Far Hive (Non-Audience)";
    }

    public static double getLastCommandedAngle() {
        return lastAimError;
    }

    public static double getLastTurnPower() {
        return lastTurnPower;
    }
}
