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

    // Starting position on blue side
    private final Pose startingPose = new Pose(
            128,
            34,
            Math.toRadians(90)
    );

    // Blue HIVE coordinates (inches)
    private static final double HIVE_X = 84;
    private static final double AWAY_Y = 88;
    private static final double AUDIENCE_Y = 53;

    // Turret servo configuration
    private static final double CENTER = 0.5;
    private static final double SERVO_TURNS = 4.5;

    private static final double GEAR_RATIO = 128.0 / 56.8;

    // Change to -1 if the turret moves backwards
    private static final double TURRET_DIRECTION = 1.0;

    @Override
    public void runOpMode() {

        // Initialize hardware
        turret = hardwareMap.get(Servo.class, "turret");

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startingPose);

        turret.setPosition(CENTER);

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // Driver controls
            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );

            // Update robot localization
            follower.update();

            Pose robot = follower.pose();

            double x = readPoseValue(robot, "x", "getX");
            double y = readPoseValue(robot, "y", "getY");
            double heading = readPoseValue(
                    robot, "heading", "getHeading"
            );

            // Calculate distance to both HIVEs
            double awayDistance = Math.hypot(
                    HIVE_X - x,
                    AWAY_Y - y
            );

            double audienceDistance = Math.hypot(
                    HIVE_X - x,
                    AUDIENCE_Y - y
            );

            // Automatically select the closer HIVE
            double targetY;
            String targetName;

            if (awayDistance < audienceDistance) {
                targetY = AWAY_Y;
                targetName = "Away HIVE";
            } else {
                targetY = AUDIENCE_Y;
                targetName = "Audience HIVE";
            }

            // Calculate horizontal direction to target
            double targetAngle = Math.atan2(
                    targetY - y,
                    HIVE_X - x
            );

            // Account for robot heading
            double turretAngle = targetAngle - heading;

            // Normalize angle between -180 and 180 degrees
            turretAngle = Math.atan2(
                    Math.sin(turretAngle),
                    Math.cos(turretAngle)
            );

            double angleDegrees = Math.toDegrees(turretAngle);

            // Convert turret angle into servo position
            double servoPosition = CENTER
                    + (TURRET_DIRECTION
                    * angleDegrees
                    * GEAR_RATIO)
                    / (SERVO_TURNS * 360.0);

            // Keep servo position between 0 and 1
            servoPosition = Math.max(
                    0.0,
                    Math.min(1.0, servoPosition)
            );

            // Continuously aim the turret
            turret.setPosition(servoPosition);

            // Driver Station telemetry
            telemetry.addData("Target", targetName);
            telemetry.addData("Robot X", "%.2f", x);
            telemetry.addData("Robot Y", "%.2f", y);

            telemetry.addData("Heading", "%.1f",
                    Math.toDegrees(heading));

            telemetry.addData("Away Distance", "%.2f",
                    awayDistance);

            telemetry.addData("Audience Distance", "%.2f",
                    audienceDistance);

            telemetry.addData("Turret Angle", "%.1f",
                    angleDegrees);

            telemetry.addData("Servo Position", "%.4f",
                    servoPosition);

            telemetry.update();
        }

        follower.stop();
    }

    // Compatibility helper for Pedro's Pose class.
    private double readPoseValue(
            Pose pose, String name, String getter) {

        try {
            return ((Number) pose.getClass()
                    .getMethod(name)
                    .invoke(pose)).doubleValue();
        } catch (Exception ignored) {
        }

        try {
            return ((Number) pose.getClass()
                    .getMethod(getter)
                    .invoke(pose)).doubleValue();
        } catch (Exception ignored) {
        }

        try {
            return ((Number) pose.getClass()
                    .getField(name)
                    .get(pose)).doubleValue();
        } catch (Exception e) {
            throw new IllegalStateException(
                    "Cannot read Pose value: " + name, e);
        }
    }
}