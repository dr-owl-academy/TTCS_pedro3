
package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class YajatAutoAimer_Turret_Blue {

    // =========================================
    // HIVE SELECTION
    // =========================================

    public enum HiveSide {
        NEAR,
        FAR
    }

    public static HiveSide selectedHive = HiveSide.NEAR;

    // =========================================
    // BLUE HIVE COORDINATES
    // =========================================

    private static final double BLUE_AUDIENCE_X = 84.2;
    private static final double BLUE_AUDIENCE_Y = 59.8;

    private static final double BLUE_NON_AUDIENCE_X = 84.2;
    private static final double BLUE_NON_AUDIENCE_Y = 86.0;

    // =========================================
    // TURRET SETTINGS
    // =========================================

    private static final String TURRET_NAME = "turret";

    private static final double SERVO_CENTER = 0.5028;

    private static final double SERVO_MIN = 0.4127;
    private static final double SERVO_MAX = 0.5483;

    // Gear ratio: 128:56.8
    private static final double GEAR_RATIO = 128.0 / 56.8;

    // Approximately 4.5 servo turns
    private static final double SERVO_RANGE =
            Math.toRadians(360.0 * 4.5);

    // =========================================
    // TRACKING
    // =========================================

    private Servo turret;

    private double lastAimError = 0.0;
    private double lastTurretPosition = SERVO_CENTER;

    // =========================================
    // INITIALIZE
    // =========================================

    public YajatAutoAimer_Turret_Blue(HardwareMap hardwareMap) {

        turret = hardwareMap.get(Servo.class, TURRET_NAME);

        lastTurretPosition = turret.getPosition();
    }

    // =========================================
    // GAMEPAD CONTROLS
    // =========================================

    public static void updateControls(Gamepad gamepad2) {

        if (gamepad2.x) {
            selectedHive = HiveSide.NEAR;
        }

        else if (gamepad2.y) {
            selectedHive = HiveSide.FAR;
        }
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
    // CALCULATE DESIRED TURRET ANGLE
    // =========================================

    public static double calculateAimHeading(Pose robotPose) {

        Pose targetHive = getTargetHive();

        double deltaX = targetHive.x() - robotPose.x();
        double deltaY = targetHive.y() - robotPose.y();

        return Math.atan2(deltaY, deltaX);
    }

    // =========================================
    // CALCULATE TURRET AIMING ERROR
    // =========================================

    public static double calculateAimAngle(Pose robotPose) {

        double desiredHeading = calculateAimHeading(robotPose);

        double robotHeading = robotPose.heading();

        return normalizeAngle(
                desiredHeading - robotHeading
        );
    }

    // =========================================
    // UPDATE TURRET
    // =========================================

    public void updateTurret(Pose robotPose) {

        double aimError = calculateAimAngle(robotPose);

        lastAimError = Math.toDegrees(aimError);

        double servoOffset =
                aimError / GEAR_RATIO / SERVO_RANGE;

        double targetPosition = SERVO_CENTER + servoOffset;

        // Clip servo to mechanical limits
        targetPosition = Math.max(
                SERVO_MIN,
                Math.min(SERVO_MAX, targetPosition)
        );

        turret.setPosition(targetPosition);

        lastTurretPosition = targetPosition;
    }

    // =========================================
    // CHECK IF TURRET IS AIMED
    // =========================================

    public boolean isAimed(Pose robotPose) {

        return Math.abs(calculateAimAngle(robotPose))
                < Math.toRadians(2.0);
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

    public double getLastCommandedAngle() {
        return lastAimError;
    }

    public double getLastTurretPosition() {
        return lastTurretPosition;
    }

}
