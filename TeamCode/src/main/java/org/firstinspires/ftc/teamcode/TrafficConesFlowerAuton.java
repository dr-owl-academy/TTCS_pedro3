
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TrafficConesFlowerAuton", group = "Traffic Cones")
public class TrafficConesFlowerAuton extends OpMode {

    // =========================
    // ADJUSTABLE VARIABLES
    // =========================

    private static final double DRIVE_DISTANCE = 5.0; // inches
    private static final double DRIVE_POWER = 0.35;

    private static final double INTAKE_POWER = 0.45;
    private static final long INTAKE_DURATION = 3000; // milliseconds

    private static final long SERVO_WAIT = 350; // milliseconds

    // =========================
    // FLOWER POSITIONS
    // =========================

    private static final double LEFT_INITIAL = 0.0017;
    private static final double RIGHT_INITIAL = 1.0;

    private static final double LEFT_DOWN = 0.6017;
    private static final double RIGHT_DOWN_INITIAL = 0.4;

    private static final double LEFT_JIGGLE = 0.5811;
    private static final double RIGHT_JIGGLE = 0.42;

    private static final double LEFT_DOWN_FINAL = 0.6017;
    private static final double RIGHT_DOWN_FINAL = 0.42;

    // =========================
    // HARDWARE
    // =========================

    private Follower follower;

    private DcMotor intake;

    private Servo leftFlower;
    private Servo rightFlower;

    // =========================
    // STATE MACHINE
    // =========================

    private int state = 0;
    private long stateStartTime;

    private Pose driveStartPose;
    private int driveDirection;

    @Override
    public void init() {

        // Initialize PedroPathing using your existing Constants.
        follower = Constants.createFollower(hardwareMap);

        // Same starting pose as your TeleOp.
        follower.setPose(
                new Pose(9, 9, Math.toRadians(90))
        );

        // Initialize intake.
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        // Initialize flower servos using the same directions as TeleOp.
        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");

        leftFlower.setDirection(Servo.Direction.FORWARD);
        rightFlower.setDirection(Servo.Direction.REVERSE);

        telemetry.addLine("Flower Test Auto Ready");
        telemetry.addLine("Starting pose: (9, 9, 90 degrees)");
        telemetry.update();
    }

    @Override
    public void start() {
        state = 0;
        stateStartTime = System.currentTimeMillis();
    }

    @Override
    public void loop() {

        // Default to stopping the drivetrain unless a drive state commands it.
        follower.manual(0, 0, 0);

        switch (state) {

            // STEP 1: Initial flower position.
            case 0:
                setFlowers(LEFT_INITIAL, RIGHT_INITIAL);
                nextState(1);
                break;

            // STEP 2: Flowers down.
            case 1:
                if (waited(SERVO_WAIT)) {
                    setFlowers(LEFT_DOWN, RIGHT_DOWN_INITIAL);
                    nextState(2);
                }
                break;

            // STEP 3: Drive forward 5 inches.
            case 2:
                if (waited(SERVO_WAIT)) {
                    beginDrive(1, 3);
                }
                break;

            // STEP 4: Jiggle.
            case 3:
                if (driveFinished()) {
                    setFlowers(LEFT_JIGGLE, RIGHT_JIGGLE);
                    nextState(4);
                }
                break;

            // STEP 5: Return directly to down position.
            // There is NO move-up step.
            case 4:
                if (waited(SERVO_WAIT)) {
                    setFlowers(LEFT_DOWN_FINAL, RIGHT_DOWN_FINAL);
                    nextState(5);
                }
                break;

            // STEP 6: Drive backward 5 inches.
            case 5:
                if (waited(SERVO_WAIT)) {
                    beginDrive(-1, 6);
                }
                break;

            // STEP 7: Intake for 3 seconds.
            case 6:
                if (driveFinished()) {
                    intake.setPower(INTAKE_POWER);
                    nextState(7);
                }
                break;

            // STEP 8: Drive forward 5 inches.
            case 7:
                if (waited(INTAKE_DURATION)) {
                    intake.setPower(0);
                    beginDrive(1, 8);
                }
                break;

            // STEP 9: Flowers down again.
            case 8:
                if (driveFinished()) {
                    setFlowers(LEFT_DOWN_FINAL, RIGHT_DOWN_FINAL);
                    nextState(9);
                }
                break;

            // STEP 10: Jiggle again.
            case 9:
                if (waited(SERVO_WAIT)) {
                    setFlowers(LEFT_JIGGLE, RIGHT_JIGGLE);
                    nextState(10);
                }
                break;

            // STEP 11: Drive backward 5 inches.
            case 10:
                if (waited(SERVO_WAIT)) {
                    beginDrive(-1, 11);
                }
                break;

            // STEP 12: Intake again for 3 seconds.
            case 11:
                if (driveFinished()) {
                    intake.setPower(INTAKE_POWER);
                    nextState(12);
                }
                break;

            // Finish.
            case 12:
                if (waited(INTAKE_DURATION)) {
                    intake.setPower(0);
                    nextState(13);
                }
                break;

            case 13:
                // Autonomous complete.
                follower.manual(0, 0, 0);
                intake.setPower(0);
                break;
        }

        // PedroPathing must update every loop.
        follower.update();

        Pose currentPose = follower.pose();

        telemetry.addData("State", state);
        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());
        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(currentPose.heading()));

        telemetry.addData("Intake Power", intake.getPower());
        telemetry.addData("Left Flower", "%.4f",
                leftFlower.getPosition());
        telemetry.addData("Right Flower", "%.4f",
                rightFlower.getPosition());

        telemetry.addData("Status",
                state == 13 ? "COMPLETE" : "RUNNING");

        telemetry.update();
    }

    // =========================
    // HELPER METHODS
    // =========================

    private void setFlowers(double left, double right) {
        leftFlower.setPosition(left);
        rightFlower.setPosition(right);
    }

    private void nextState(int next) {
        state = next;
        stateStartTime = System.currentTimeMillis();
    }

    private boolean waited(long duration) {
        return System.currentTimeMillis() - stateStartTime >= duration;
    }

    private void beginDrive(int direction, int nextState) {
        driveDirection = direction;
        driveStartPose = follower.pose();
        state = nextState;
    }

    private boolean driveFinished() {

        Pose currentPose = follower.pose();

        // Measure movement along the robot's starting heading.
        double dx = currentPose.x() - driveStartPose.x();
        double dy = currentPose.y() - driveStartPose.y();

        double heading = driveStartPose.heading();

        double projectedDistance =
                dx * Math.cos(heading) +
                        dy * Math.sin(heading);

        double distanceTravelled =
                driveDirection * projectedDistance;

        if (distanceTravelled >= DRIVE_DISTANCE) {
            follower.manual(0, 0, 0);
            return true;
        }

        // Positive direction = forward.
        // Negative direction = backward.
        follower.manual(driveDirection * DRIVE_POWER, 0, 0);

        return false;
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();

        intake.setPower(0);
    }
}
