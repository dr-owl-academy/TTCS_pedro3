
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
// hi
@Autonomous(name = "Traffic Cones Flower Auton", group = "Traffic Cones")
public class TrafficConesFlowerAuton extends OpMode {

    // Drive settings
    private static final double FORWARD_DISTANCE = 6.0;
    private static final double BACKWARD_DISTANCE = 1.0;
    private static final double DRIVE_POWER = 0.5;

    // Intake settings
    private static final double INTAKE_POWER = 0.6;
    private static final long INTAKE_DURATION_MS = 5000;

    // Timing
    private static final long STEP_WAIT_MS = 500;

    // Original INIT positions
    private static final double LEFT_INITIAL = 0.0017;
    private static final double RIGHT_INITIAL = 1.0;

    // Down positions
    private static final double LEFT_DOWN = 0.6017;
    private static final double RIGHT_DOWN = 0.4;

    // Partial positions
    private static final double LEFT_PARTIAL = 0.5511;
    private static final double RIGHT_PARTIAL = 0.45;

    private Follower follower;
    private Servo leftFlower;
    private Servo rightFlower;
    private DcMotor intake;

    private enum State {
        WAIT_BEFORE_FORWARD,
        DRIVE_FORWARD,
        WAIT_BEFORE_INTAKE,
        INTAKE,
        WAIT_BEFORE_BACKWARD,
        DRIVE_BACKWARD,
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
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Intake MUST start OFF
        intake.setPower(0);

        // Original flower positions during INIT
        setFlowersOriginal();

        telemetry.addLine("Traffic Cones Flower Auton");
        telemetry.addLine("Ready - Intake OFF");
        telemetry.update();
    }

    @Override
    public void start() {
        // Safety: intake OFF
        intake.setPower(0);

        // Move flowers down
        setFlowersDown();

        enterState(State.WAIT_BEFORE_FORWARD);
    }

    @Override
    public void loop() {

        // SAFETY CHECK:
        // Intake is OFF during every state except INTAKE.
        if (state != State.INTAKE) {
            intake.setPower(0);
        }

        switch (state) {

            case WAIT_BEFORE_FORWARD:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(1, State.DRIVE_FORWARD);
                }
                break;

            case DRIVE_FORWARD:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);

                    // Move flowers to partial position
                    setFlowersPartial();

                    enterState(State.WAIT_BEFORE_INTAKE);
                } else {
                    drive();
                }
                break;

            case WAIT_BEFORE_INTAKE:
                if (waitFinished(STEP_WAIT_MS)) {
                    intake.setPower(INTAKE_POWER);
                    enterState(State.INTAKE);
                }
                break;

            case INTAKE:
                if (waitFinished(INTAKE_DURATION_MS)) {
                    // Turn intake OFF immediately
                    intake.setPower(0);

                    // Return flowers to original INIT positions
                    setFlowersOriginal();

                    enterState(State.WAIT_BEFORE_BACKWARD);
                }
                break;

            case WAIT_BEFORE_BACKWARD:
                if (waitFinished(STEP_WAIT_MS)) {
                    beginDrive(-1, State.DRIVE_BACKWARD);
                }
                break;

            case DRIVE_BACKWARD:
                if (driveFinished()) {
                    follower.manual(0, 0, 0);
                    intake.setPower(0);
                    enterState(State.FINISHED);
                } else {
                    drive();
                }
                break;

            case FINISHED:
                follower.manual(0, 0, 0);
                intake.setPower(0);
                break;
        }

        follower.update();

        telemetry.addData("State", state);
        telemetry.addData("Intake Power", "%.2f", intake.getPower());
        telemetry.addData("Left Flower", "%.4f", leftFlower.getPosition());
        telemetry.addData("Right Flower", "%.4f", rightFlower.getPosition());
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(follower.pose().heading()));

        telemetry.update();
    }

    private void setFlowersOriginal() {
        leftFlower.setPosition(LEFT_INITIAL);
        rightFlower.setPosition(RIGHT_INITIAL);
    }

    private void setFlowersDown() {
        leftFlower.setPosition(LEFT_DOWN);
        rightFlower.setPosition(RIGHT_DOWN);
    }

    private void setFlowersPartial() {
        leftFlower.setPosition(LEFT_PARTIAL);
        rightFlower.setPosition(RIGHT_PARTIAL);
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

        // Always stop intake when OpMode ends
        intake.setPower(0);
    }
}
