
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Blue Auto Aim Karim", group = "Auto Aim")
public class BlueAutoAimKarim extends OpMode {

    // ==========================================
    // STARTING POSITION
    // ==========================================

    private static final double START_X = 128;
    private static final double START_Y = 34;
    private static final double START_HEADING = 90;

    // ==========================================
    // BLUE HIVE COORDINATES
    // ==========================================

    private static final double AWAY_X = 84;
    private static final double AWAY_Y = 88;

    private static final double AUDIENCE_X = 84;
    private static final double AUDIENCE_Y = 53;

    private static final double DIVIDER_Y = 72;

    // ==========================================
    // SHOOTER POSITIONS
    // ==========================================

    private static final double POLLEN_X_MM = 97.461;
    private static final double POLLEN_Y_MM = -135.0;

    private static final double NECTAR_X_MM = -87.035;
    private static final double NECTAR_Y_MM = -145.59;

    private static final double MM_PER_INCH = 25.4;

    // ==========================================
    // TURRET SERVO AND GEARING
    // ==========================================

    private static final double SERVO_TURNS = 4.5;

    private static final double SERVO_GEAR = 56.8;
    private static final double SHOOTER_GEAR = 128.0;

    private static final double GEAR_RATIO =
            SERVO_GEAR / SHOOTER_GEAR;

    private static final double TURRET_RANGE =
            SERVO_TURNS * GEAR_RATIO * 360.0;

    private static final double SERVO_CENTER = 0.5;

    private static final double TURRET_DIRECTION = 1.0;

    // ==========================================
    // HARDWARE
    // ==========================================

    private Follower follower;
    private Servo turret;

    // ==========================================
    // AIMING SELECTION
    // ==========================================

    private boolean pollenSelected = false;
    private boolean nectarSelected = false;

    private String selectedHive = "None";

    // ==========================================
    // AIMING TELEMETRY
    // ==========================================

    private double shooterX;
    private double shooterY;

    private double targetX;
    private double targetY;

    private double targetAngle;
    private double relativeAngle;

    private double servoPosition = SERVO_CENTER;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        turret = hardwareMap.get(Servo.class, "turret");

        turret.setPosition(SERVO_CENTER);

        telemetry.addLine("Blue Auto Aim Initialized");
        telemetry.addData("Pedro Pathing", "Version 3");
        telemetry.update();
    }

    // ==========================================
    // START
    // ==========================================

    @Override
    public void start() {

        turret.setPosition(SERVO_CENTER);

        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
    }

    // ==========================================
    // MAIN LOOP
    // ==========================================

    @Override
    public void loop() {

        // DRIVING

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();

        // ==========================================
        // SHOOTER SELECTION - GAMEPAD 1
        // ==========================================

        if (gamepad1.aWasPressed()) {

            pollenSelected = true;
            nectarSelected = false;
        }

        if (gamepad1.bWasPressed()) {

            pollenSelected = false;
            nectarSelected = true;
        }

        // ==========================================
        // AUTOMATIC AIMING
        // ==========================================

        if (pollenSelected || nectarSelected) {

            updateAutoAim();

        } else {

            servoPosition = SERVO_CENTER;
            turret.setPosition(servoPosition);
        }

        // ==========================================
        // TELEMETRY
        // ==========================================

        Pose pose = follower.pose();

        telemetry.addLine("===== ROBOT =====");

        telemetry.addData("Robot X", "%.2f", pose.x());
        telemetry.addData("Robot Y", "%.2f", pose.y());

        telemetry.addData(
                "Robot Heading",
                "%.2f degrees",
                Math.toDegrees(pose.heading())
        );

        telemetry.addLine("===== AUTO AIM =====");

        telemetry.addData(
                "Selected Shooter",
                pollenSelected ? "POLLEN" :
                        nectarSelected ? "NECTAR" : "NONE"
        );

        telemetry.addData("Selected Hive", selectedHive);

        telemetry.addData(
                "Hive Coordinates",
                "(%.2f, %.2f)",
                targetX,
                targetY
        );

        telemetry.addData(
                "Shooter Field Position",
                "(%.2f, %.2f)",
                shooterX,
                shooterY
        );

        telemetry.addData(
                "Target Angle",
                "%.2f degrees",
                targetAngle
        );

        telemetry.addData(
                "Relative Angle",
                "%.2f degrees",
                relativeAngle
        );

        telemetry.addData(
                "Turret Servo Position",
                "%.4f",
                servoPosition
        );

        telemetry.addData(
                "Turret Total Range",
                "%.3f degrees",
                TURRET_RANGE
        );

        telemetry.update();
    }

    // ==========================================
    // AUTOMATIC AIMING CALCULATION
    // ==========================================

    private void updateAutoAim() {

        Pose pose = follower.pose();

        double robotX = pose.x();
        double robotY = pose.y();

        double heading = pose.heading();

        // ==========================================
        // SELECT BLUE HIVE
        // ==========================================

        if (robotY < DIVIDER_Y) {

            targetX = AUDIENCE_X;
            targetY = AUDIENCE_Y;

            selectedHive = "BLUE AUDIENCE";

        } else {

            targetX = AWAY_X;
            targetY = AWAY_Y;

            selectedHive = "BLUE AWAY";
        }

        // ==========================================
        // GET SELECTED SHOOTER OFFSET
        // ==========================================

        double localX;
        double localY;

        if (pollenSelected) {

            localX = POLLEN_X_MM / MM_PER_INCH;
            localY = POLLEN_Y_MM / MM_PER_INCH;

        } else {

            localX = NECTAR_X_MM / MM_PER_INCH;
            localY = NECTAR_Y_MM / MM_PER_INCH;
        }

        // ==========================================
        // TRANSFORM SHOOTER POSITION INTO FIELD
        // COORDINATES
        // ==========================================

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double fieldOffsetX =
                localX * cos - localY * sin;

        double fieldOffsetY =
                localX * sin + localY * cos;

        shooterX = robotX + fieldOffsetX;
        shooterY = robotY + fieldOffsetY;

        // ==========================================
        // CALCULATE ANGLE TO HIVE
        // ==========================================

        double deltaX = targetX - shooterX;
        double deltaY = targetY - shooterY;

        targetAngle = Math.atan2(deltaY, deltaX);

        // Convert field angle into robot-relative angle

        double angle = targetAngle - heading;

        angle = normalizeRadians(angle);

        relativeAngle = Math.toDegrees(angle);

        // ==========================================
        // A SHOOTER EXTRA ANGLE ADJUSTMENT
        // B REMAINS UNCHANGED
        // ==========================================

        if (pollenSelected) {

            // Calculate the angular difference between
            // the two shooter positions.

            double pollenX = POLLEN_X_MM / MM_PER_INCH;
            double pollenY = POLLEN_Y_MM / MM_PER_INCH;

            double nectarX = NECTAR_X_MM / MM_PER_INCH;
            double nectarY = NECTAR_Y_MM / MM_PER_INCH;

            double pollenFieldX =
                    pollenX * cos - pollenY * sin;

            double pollenFieldY =
                    pollenX * sin + pollenY * cos;

            double nectarFieldX =
                    nectarX * cos - nectarY * sin;

            double nectarFieldY =
                    nectarX * sin + nectarY * cos;

            double pollenAngle = Math.atan2(
                    targetY - (robotY + pollenFieldY),
                    targetX - (robotX + pollenFieldX)
            );

            double nectarAngle = Math.atan2(
                    targetY - (robotY + nectarFieldY),
                    targetX - (robotX + nectarFieldX)
            );

            double difference = normalizeRadians(
                    nectarAngle - pollenAngle
            );

            // Shift pollen farther in the direction
            // that nectar currently aims.

            angle = normalizeRadians(
                    angle + 2.0 * difference
            );

            relativeAngle = Math.toDegrees(angle);
        }

        // ==========================================
        // CONVERT ANGLE INTO SERVO POSITION
        // ==========================================

        double servoOffset =
                (relativeAngle / TURRET_RANGE)
                        * TURRET_DIRECTION;

        servoPosition = SERVO_CENTER + servoOffset;

        // ==========================================
        // SERVO SAFETY LIMITS
        // ==========================================

        servoPosition = Math.max(
                0.0,
                Math.min(1.0, servoPosition)
        );

        turret.setPosition(servoPosition);
    }

    // ==========================================
    // NORMALIZE ANGLES
    // ==========================================

    private double normalizeRadians(double angle) {

        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }

        return angle;
    }
}
