package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "riverAutoAimBlue", group = "TeleOp")
public class riverAutoAimBlue extends LinearOpMode {

    private Follower follower;
    private Servo turret;

    // =========================
    // STARTING POSITION
    // =========================

    private static final double START_X = 128.0;
    private static final double START_Y = 34.0;
    private static final double START_HEADING = Math.toRadians(90);

    // =========================
    // BLUE HIVE COORDINATES
    // =========================

    private static final double HIVE_X = 84.0;

    private static final double AWAY_HIVE_Y = 88.0;
    private static final double AUDIENCE_HIVE_Y = 53.0;

    // =========================
    // TURRET SETTINGS
    // =========================

    private static final double TURRET_CENTER = 0.5;

    private static final double SERVO_TURNS = 4.5;

    private static final double GEAR_RATIO = 128.0 / 56.8;

    // Change to -1.0 if the turret rotates backward.
    private static final double TURRET_DIRECTION = 1.0;

    // =========================
    // SHOOTER OFFSETS
    // =========================

    // Nectar offsets in millimeters
    private static final double NECTAR_X_MM = -87.035;
    private static final double NECTAR_Y_MM = -145.590;

    // Pollen offsets in millimeters
    private static final double POLLEN_X_MM = 97.461;
    private static final double POLLEN_Y_MM = -135.000;

    private static final double MM_PER_INCH = 25.4;

    // =========================
    // MAIN TELEOP
    // =========================

    @Override
    public void runOpMode() {

        follower = Constants.createFollower(hardwareMap);

        turret = hardwareMap.get(Servo.class, "turret");

        // Pedro 3 starting position
        follower.setPose(
                new Pose(START_X, START_Y, START_HEADING)
        );

        turret.setPosition(TURRET_CENTER);

        telemetry.addLine("Blue Auto Aim Ready");
        telemetry.addLine("Hold X: Nectar");
        telemetry.addLine("Hold Y: Pollen");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================
            // DRIVETRAIN CONTROL
            // =========================

            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            // Pedro 3 manual driving
            follower.manual(
                    forward,
                    strafe,
                    turn
            );

            follower.update();

            // =========================
            // GET ROBOT POSITION
            // =========================

            // Pedro 3 pose methods
            Pose pose = follower.pose();

            double robotX = pose.x();
            double robotY = pose.y();
            double robotHeading = pose.heading();

            // =========================
            // SHOOTER SELECTION
            // =========================

            String activeShooter = "None";

            if (gamepad1.x) {

                activeShooter = "Nectar";

                aimTurret(
                        robotX,
                        robotY,
                        robotHeading,
                        NECTAR_X_MM,
                        NECTAR_Y_MM
                );

            } else if (gamepad1.y) {

                activeShooter = "Pollen";

                aimTurret(
                        robotX,
                        robotY,
                        robotHeading,
                        POLLEN_X_MM,
                        POLLEN_Y_MM
                );
            }

            // If neither button is held, the turret
            // stays at its last commanded position.

            // =========================
            // TELEMETRY
            // =========================

            telemetry.addData("Shooter", activeShooter);

            telemetry.addData("Robot X", "%.2f", robotX);
            telemetry.addData("Robot Y", "%.2f", robotY);

            telemetry.addData(
                    "Robot Heading",
                    "%.1f",
                    Math.toDegrees(robotHeading)
            );

            telemetry.addData(
                    "Turret Position",
                    "%.4f",
                    turret.getPosition()
            );

            telemetry.update();
        }

        follower.stop();
    }

    // =========================
    // AUTO AIM CALCULATION
    // =========================

    private void aimTurret(
            double robotX,
            double robotY,
            double robotHeading,
            double offsetXmm,
            double offsetYmm
    ) {

        // Convert millimeters to inches.
        double offsetX = offsetXmm / MM_PER_INCH;
        double offsetY = offsetYmm / MM_PER_INCH;

        // =========================
        // FIND CLOSEST HIVE
        // =========================

        double distanceAway = Math.hypot(
                HIVE_X - robotX,
                AWAY_HIVE_Y - robotY
        );

        double distanceAudience = Math.hypot(
                HIVE_X - robotX,
                AUDIENCE_HIVE_Y - robotY
        );

        double targetX = HIVE_X;
        double targetY;

        String targetName;

        if (distanceAway < distanceAudience) {

            targetY = AWAY_HIVE_Y;
            targetName = "Away Hive";

        } else {

            targetY = AUDIENCE_HIVE_Y;
            targetName = "Audience Hive";
        }

        // =========================
        // TARGET DIRECTION
        // =========================

        double dx = targetX - robotX;
        double dy = targetY - robotY;

        double distance = Math.hypot(dx, dy);

        double targetAngle = Math.atan2(dy, dx);

        // =========================
        // SHOOTER OFFSET CORRECTION
        // =========================

        // Assumes:
        // Positive shooter X = right
        // Positive shooter Y = forward
        //
        // Pedro's heading is measured counterclockwise
        // from the field's positive X axis.

        double lateralRatio =
                offsetX / Math.max(distance, 0.001);

        lateralRatio = clamp(lateralRatio, -1.0, 1.0);

        double offsetCorrection = Math.asin(lateralRatio);

        // Calculate the turret angle relative
        // to the robot's current heading.

        double turretAngle = normalizeAngle(
                targetAngle
                        - robotHeading
                        + offsetCorrection
        );

        // =========================
        // SERVO CONVERSION
        // =========================

        // Convert turret rotation into the servo's
        // normalized position from 0.0 to 1.0.

        double servoChange =
                turretAngle
                        / (2.0 * Math.PI)
                        * GEAR_RATIO
                        / SERVO_TURNS;

        double servoPosition =
                TURRET_CENTER
                        + servoChange * TURRET_DIRECTION;

        servoPosition = clamp(servoPosition, 0.0, 1.0);

        turret.setPosition(servoPosition);

        // =========================
        // AIMING TELEMETRY
        // =========================

        telemetry.addData("Target", targetName);

        telemetry.addData(
                "Target Distance",
                "%.2f in",
                distance
        );

        telemetry.addData(
                "Turret Angle",
                "%.2f deg",
                Math.toDegrees(turretAngle)
        );

        telemetry.addData(
                "Shooter X Offset",
                "%.3f mm",
                offsetXmm
        );

        telemetry.addData(
                "Shooter Y Offset",
                "%.3f mm",
                offsetYmm
        );
    }

    // =========================
    // ANGLE NORMALIZATION
    // =========================

    private double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }

        return angle;
    }

    // =========================
    // CLAMP HELPER
    // =========================

    private double clamp(
            double value,
            double min,
            double max
    ) {

        return Math.max(min, Math.min(max, value));
    }
}