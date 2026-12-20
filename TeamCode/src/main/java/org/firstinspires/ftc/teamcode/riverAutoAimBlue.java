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
    // STARTING ROBOT POSITION
    // =========================

    private static final double START_X = 128;
    private static final double START_Y = 34;
    private static final double START_HEADING = Math.toRadians(90);

    // =========================
    // BLUE HIVE COORDINATES
    // =========================

    private static final double HIVE_X = 84;
    private static final double AWAY_HIVE_Y = 88;
    private static final double AUDIENCE_HIVE_Y = 53;

    // =========================
    // SHOOTER OFFSETS
    // Millimeters converted to inches
    // =========================

    // Pollen
    private static final double POLLEN_X = 97.461 / 25.4;
    private static final double POLLEN_Y = -135.000 / 25.4;

    // Nectar
    private static final double NECTAR_X = -87.035 / 25.4;
    private static final double NECTAR_Y = -145.590 / 25.4;

    // =========================
    // TURRET SETTINGS
    // =========================

    private static final double SERVO_CENTER = 0.5;
    private static final double SERVO_TURNS = 4.5;
    private static final double GEAR_RATIO = 128.0 / 56.8;

    // Change to -1.0 if the turret rotates backwards
    private static final double TURRET_DIRECTION = 1.0;

    // Default shooter: Pollen
    private boolean usePollen = true;

    @Override
    public void runOpMode() {

        // Initialize PedroPathing
        follower = Constants.createFollower(hardwareMap);

        // Initialize turret
        turret = hardwareMap.get(Servo.class, "turret");

        // Set starting position
        follower.setPose(
                new Pose(START_X, START_Y, START_HEADING)
        );

        // Center turret before starting
        turret.setPosition(SERVO_CENTER);

        telemetry.addLine("Blue Auto Aim Ready");
        telemetry.addLine("Default Shooter: Pollen");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            // =========================
            // DRIVER CONTROLS
            // =========================

            // Left joystick: forward/backward and strafe
            // Right joystick: rotate
            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );

            // Update drivetrain and localization
            follower.update();

            // =========================
            // SHOOTER SELECTION
            // =========================

            // A = Pollen
            if (gamepad1.a) {
                usePollen = true;
            }

            // B = Nectar
            if (gamepad1.b) {
                usePollen = false;
            }

            // Selection remains active after release

            // =========================
            // ROBOT POSITION
            // =========================

            Pose robotPose = follower.pose();

            double robotX = robotPose.x();
            double robotY = robotPose.y();
            double robotHeading = robotPose.heading();

            // =========================
            // FIND CLOSEST HIVE
            // =========================

            double awayDistance = Math.hypot(
                    HIVE_X - robotX,
                    AWAY_HIVE_Y - robotY
            );

            double audienceDistance = Math.hypot(
                    HIVE_X - robotX,
                    AUDIENCE_HIVE_Y - robotY
            );

            boolean targetingAway = awayDistance < audienceDistance;

            double targetX = HIVE_X;

            double targetY = targetingAway
                    ? AWAY_HIVE_Y
                    : AUDIENCE_HIVE_Y;

            // =========================
            // SELECT SHOOTER OFFSET
            // =========================

            double shooterX = usePollen ? POLLEN_X : NECTAR_X;
            double shooterY = usePollen ? POLLEN_Y : NECTAR_Y;

            // =========================
            // CONTINUOUS TURRET AIMING
            // =========================

            double turretPosition = calculateTurretPosition(
                    robotX,
                    robotY,
                    robotHeading,
                    targetX,
                    targetY,
                    shooterX,
                    shooterY
            );

            turret.setPosition(turretPosition);

            // =========================
            // TELEMETRY
            // =========================

            telemetry.addData("Robot X", robotX);
            telemetry.addData("Robot Y", robotY);
            telemetry.addData("Heading", Math.toDegrees(robotHeading));

            telemetry.addData("Away Distance", awayDistance);
            telemetry.addData("Audience Distance", audienceDistance);

            telemetry.addData("Target HIVE",
                    targetingAway ? "Away" : "Audience");

            telemetry.addData("Selected Shooter",
                    usePollen ? "Pollen" : "Nectar");

            telemetry.addData("Turret Position", turretPosition);

            telemetry.update();
        }

        follower.stop();
    }

    // =========================
    // TURRET AIMING CALCULATION
    // =========================

    private double calculateTurretPosition(
            double robotX,
            double robotY,
            double robotHeading,
            double targetX,
            double targetY,
            double shooterX,
            double shooterY) {

        double dx = targetX - robotX;
        double dy = targetY - robotY;

        double distance = Math.hypot(dx, dy);

        // Calculate direction from robot to HIVE
        double targetAngle = Math.atan2(dy, dx);

        // Calculate angle relative to robot heading
        double relativeAngle = targetAngle - robotHeading;

        // Correct for sideways shooter offset
        double ratio = shooterX / Math.max(distance, 0.001);

        ratio = Math.max(-1.0, Math.min(1.0, ratio));

        double offsetCorrection = Math.asin(ratio);

        double turretAngle = relativeAngle + offsetCorrection;

        // Normalize angle to -180 through +180 degrees
        turretAngle = Math.atan2(
                Math.sin(turretAngle),
                Math.cos(turretAngle)
        );

        // Convert turret rotation into servo position
        double servoChange = turretAngle * GEAR_RATIO
                / (2.0 * Math.PI * SERVO_TURNS);

        double position = SERVO_CENTER
                + TURRET_DIRECTION * servoChange;

        // Keep servo position between 0 and 1
        return Math.max(0.0, Math.min(1.0, position));
    }
}