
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

    // Adjustable drive values
    private static final double FORWARD_DISTANCE = 6.0;
    private static final double BACKWARD_DISTANCE = 1.0;
    private static final double DRIVE_POWER = 0.5;

    private static final double INTAKE_POWER = 0.45;
    private static final long INTAKE_DURATION_MS = 3000;

    // Timing between steps
    private static final long STEP_WAIT_MS = 500;

    // Flower positions
    private static final double LEFT_INITIAL = 0.0017;
    private static final double RIGHT_INITIAL = 1.0;

    private static final double LEFT_DOWN = 0.6017;
    private static final double RIGHT_DOWN = 0.4;

    private static final double LEFT_JIGGLE = 0.5811;
    private static final double RIGHT_JIGGLE = 0.42;

    // Position to return to after a jiggle
    private static final double LEFT_RETURN = 0.6017;
    private static final double RIGHT_RETURN = 0.42;

    private Follower follower;
    private Servo leftFlower;
    private Servo rightFlower;
    private DcMotor intake;

    private enum State {
        WAIT_BEFORE_FIRST_DRIVE,
        DRIVE_FORWARD_1,
        WAIT_BEFORE_JIGGLE_1,
        WAIT_AFTER_JIGGLE_1,
        WAIT_BEFORE_BACKWARD_1,

        DRIVE_BACKWARD_1,
        WAIT_BEFORE_INTAKE_1,
        INTAKE_1,
        WAIT_BEFORE_FORWARD_2,

        DRIVE_FORWARD_2,
        WAIT_BEFORE_JIGGLE_2,
        WAIT_AFTER_JIGGLE_2,
        WAIT_BEFORE_BACKWARD_2,

        DRIVE_BACKWARD_2,
        WAIT_BEFORE_INTAKE_2,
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

        // Starting flower position
        leftFlower.setPosition(LEFT_INITIAL);
        rightFlower.setPosition(RIGHT_INITIAL);

        telemetry.addLine("Traffic Cones Flower Auton");
        telemetry.addLine("Start pose: (9, 9, 90 degrees)");
        telemetry.update();
    }

    @Override
    public void start() {
        // Bring the flowers down immediately
        setFlowersDownInitial();

        // Pause before driving forward
        enterState(State.WAIT_BEFORE_FIRST_DRIVE);
    }

    @Override
    public void loop() {
        switch (state) {

            case WAIT_BEFORE_FIRST_DRIVE:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(1, State.DRIVE_FORWARD_1);
                }
                break;

            case DRIVE_FORWARD_1:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    enterState(State.WAIT_BEFORE_JIGGLE_1);
                } else {
                    drive();
                }
                break;

            case WAIT_BEFORE_JIGGLE_1:
                if (waitFinished(STEP_WAIT_MS)) {
                    setFlowersJiggle();
                    enterState(State.WAIT_AFTER_JIGGLE_1);
                }
                break;

            case WAIT_AFTER_JIGGLE_1:
                if (waitFinished(STEP_WAIT_MS)) {
                    setFlowersReturn();
                    enterState(State.WAIT_BEFORE_BACKWARD_1);
                }
                break;

            case WAIT_BEFORE_BACKWARD_1:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(-1, State.DRIVE_BACKWARD_1);
                }
                break;

            case DRIVE_BACKWARD_1:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    enterState(State.WAIT_BEFORE_INTAKE_1);
                } else {
                    drive();
                }
                break;

            case WAIT_BEFORE_INTAKE_1:
                if (waitFinished(STEP_WAIT_MS)) {
                    intake.setPower(INTAKE_POWER);
                    enterState(State.INTAKE_1);
                }
                break;

            case INTAKE_1:
                if (waitFinished(INTAKE_DURATION_MS)) {
                    intake.setPower(0);
                    enterState(State.WAIT_BEFORE_FORWARD_2);
                }
                break;

            case WAIT_BEFORE_FORWARD_2:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(1, State.DRIVE_FORWARD_2);
                }
                break;

            case DRIVE_FORWARD_2:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    setFlowersReturn();
                    enterState(State.WAIT_BEFORE_JIGGLE_2);
                } else {
                    drive();
                }
                break;

            case WAIT_BEFORE_JIGGLE_2:
                if (waitFinished(STEP_WAIT_MS)) {
                    setFlowersJiggle();
                    enterState(State.WAIT_AFTER_JIGGLE_2);
                }
                break;

            case WAIT_AFTER_JIGGLE_2:
                if (waitFinished(STEP_WAIT_MS)) {
                    setFlowersReturn();
                    enterState(State.WAIT_BEFORE_BACKWARD_2);
                }
                break;

            case WAIT_BEFORE_BACKWARD_2:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(-1, State.DRIVE_BACKWARD_2);
                }
                break;

            case DRIVE_BACKWARD_2:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    enterState(State.WAIT_BEFORE_INTAKE_2);
                } else {
                    drive();
                }
                break;

            case WAIT_BEFORE_INTAKE_2:
                if (waitFinished(STEP_WAIT_MS)) {
                    intake.setPower(INTAKE_POWER);
                    enterState(State.INTAKE_2);
                }
                break;

            case INTAKE_2:
                if (waitFinished(INTAKE_DURATION_MS)) {
                    intake.setPower(0);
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

    private void setFlowersDownInitial() {
        leftFlower.setPosition(LEFT_DOWN);
        rightFlower.setPosition(RIGHT_DOWN);
    }

    private void setFlowersJiggle() {
        leftFlower.setPosition(LEFT_JIGGLE);
        rightFlower.setPosition(RIGHT_JIGGLE);
    }

    private void setFlowersReturn() {
        leftFlower.setPosition(LEFT_RETURN);
        rightFlower.setPosition(RIGHT_RETURN);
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

        double traveled = dx * Math.cos(heading)
                + dy * Math.sin(heading);

        double targetDistance = driveDirection > 0
                ? FORWARD_DISTANCE
                : BACKWARD_DISTANCE;

        return traveled * driveDirection >= targetDistance;
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
        intake.setPower(0);
    }
}
