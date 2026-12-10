
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Traffic Cones Flower Auton", group = "Traffic Cones")
public class TrafficConesFlowerAuton extends OpMode {

    // Adjustable values
    private static final double DRIVE_DISTANCE = 5.0;
    private static final double DRIVE_POWER = 0.35;

    private static final double INTAKE_POWER = 0.45;
    private static final long INTAKE_DURATION_MS = 3000;

    private static final long SERVO_WAIT_MS = 350;
    private static final long JIGGLE_WAIT_MS = 1000;

    // Flower positions
    private static final double LEFT_INITIAL = 0.0017;
    private static final double RIGHT_INITIAL = 1.0;

    private static final double LEFT_DOWN = 0.6017;
    private static final double RIGHT_DOWN = 0.4;

    private static final double LEFT_JIGGLE = 0.5811;
    private static final double RIGHT_JIGGLE = 0.42;

    private Follower follower;
    private Servo leftFlower;
    private Servo rightFlower;
    private DcMotor intake;

    private enum State {
        WAIT_INITIAL_DOWN,

        DRIVE_FORWARD_1,
        WAIT_BEFORE_JIGGLE_1,
        WAIT_AFTER_JIGGLE_1,
        WAIT_AFTER_DOWN_1,

        DRIVE_BACKWARD_1,
        INTAKE_1,

        DRIVE_FORWARD_2,
        WAIT_BEFORE_JIGGLE_2,
        WAIT_AFTER_JIGGLE_2,

        DRIVE_BACKWARD_2,
        INTAKE_2,

        FINISHED
    }

    private State state;

    private long stateStartTime;

    private Pose driveStartPose;
    private double driveDirection;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(9, 9, Math.toRadians(90)));

        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");

        leftFlower.setDirection(Servo.Direction.FORWARD);
        rightFlower.setDirection(Servo.Direction.REVERSE);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Initial flower position
        leftFlower.setPosition(LEFT_INITIAL);
        rightFlower.setPosition(RIGHT_INITIAL);

        telemetry.addLine("Traffic Cones Flower Auton");
        telemetry.addLine("Start pose: (9, 9, 90 degrees)");
        telemetry.update();
    }

    @Override
    public void start() {
        state = State.WAIT_INITIAL_DOWN;
        stateStartTime = System.currentTimeMillis();
    }

    @Override
    public void loop() {

        switch (state) {

            // Lower flowers
            case WAIT_INITIAL_DOWN:
                if (waitFinished(SERVO_WAIT_MS)) {
                    setFlowersDown();
                    beginDrive(1, State.DRIVE_FORWARD_1);
                }
                break;

            // First forward drive
            case DRIVE_FORWARD_1:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    enterState(State.WAIT_BEFORE_JIGGLE_1);
                } else {
                    drive();
                }
                break;

            // Wait one second BEFORE first jiggle
            case WAIT_BEFORE_JIGGLE_1:
                if (waitFinished(JIGGLE_WAIT_MS)) {
                    setFlowersJiggle();
                    enterState(State.WAIT_AFTER_JIGGLE_1);
                }
                break;

            // Let jiggle position settle
            case WAIT_AFTER_JIGGLE_1:
                if (waitFinished(SERVO_WAIT_MS)) {
                    setFlowersDown();
                    enterState(State.WAIT_AFTER_DOWN_1);
                }
                break;

            // Let flowers settle before driving backward
            case WAIT_AFTER_DOWN_1:
                if (waitFinished(SERVO_WAIT_MS)) {
                    beginDrive(-1, State.DRIVE_BACKWARD_1);
                }
                break;

            // First backward drive
            case DRIVE_BACKWARD_1:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    intake.setPower(INTAKE_POWER);
                    enterState(State.INTAKE_1);
                } else {
                    drive();
                }
                break;

            // First intake period
            case INTAKE_1:
                if (waitFinished(INTAKE_DURATION_MS)) {
                    intake.setPower(0);
                    beginDrive(1, State.DRIVE_FORWARD_2);
                }
                break;

            // Second forward drive
            case DRIVE_FORWARD_2:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);

                    // Set flowers down again after arriving
                    setFlowersDown();
                    enterState(State.WAIT_BEFORE_JIGGLE_2);
                } else {
                    drive();
                }
                break;

            // Wait one second BEFORE second jiggle
            case WAIT_BEFORE_JIGGLE_2:
                if (waitFinished(JIGGLE_WAIT_MS)) {
                    setFlowersJiggle();
                    enterState(State.WAIT_AFTER_JIGGLE_2);
                }
                break;

            // Let second jiggle settle
            case WAIT_AFTER_JIGGLE_2:
                if (waitFinished(SERVO_WAIT_MS)) {
                    beginDrive(-1, State.DRIVE_BACKWARD_2);
                }
                break;

            // Second backward drive
            case DRIVE_BACKWARD_2:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    intake.setPower(INTAKE_POWER);
                    enterState(State.INTAKE_2);
                } else {
                    drive();
                }
                break;

            // Second intake period
            case INTAKE_2:
                if (waitFinished(INTAKE_DURATION_MS)) {
                    intake.setPower(0);
                    follower.manual(0, 0, 0);
                    enterState(State.FINISHED);
                }
                break;

            case FINISHED:
                follower.manual(0, 0, 0);
                intake.setPower(0);
                break;
        }

        follower.update();

        telemetry.addData("State", state);
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Intake Power", "%.2f", intake.getPower());
        telemetry.update();
    }

    private void setFlowersDown() {
        leftFlower.setPosition(LEFT_DOWN);
        rightFlower.setPosition(RIGHT_DOWN);
    }

    private void setFlowersJiggle() {
        leftFlower.setPosition(LEFT_JIGGLE);
        rightFlower.setPosition(RIGHT_JIGGLE);
    }

    private void enterState(State newState) {
        state = newState;
        stateStartTime = System.currentTimeMillis();
    }

    private boolean waitFinished(long duration) {
        return System.currentTimeMillis() - stateStartTime >= duration;
    }

    private void beginDrive(double direction, State driveState) {
        driveDirection = direction;
        driveStartPose = follower.pose();
        enterState(driveState);
    }

    private void drive() {
        follower.manual(driveDirection * DRIVE_POWER, 0, 0);
    }

    private boolean driveFinished() {
        Pose currentPose = follower.pose();

        double heading = driveStartPose.heading();

        double dx = currentPose.x() - driveStartPose.x();
        double dy = currentPose.y() - driveStartPose.y();

        // Measure movement along the robot's starting heading
        double traveled = dx * Math.cos(heading)
                + dy * Math.sin(heading);

        return traveled * driveDirection >= DRIVE_DISTANCE;
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
        intake.setPower(0);
    }
}
