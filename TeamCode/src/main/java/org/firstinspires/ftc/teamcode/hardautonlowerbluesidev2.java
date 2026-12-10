package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "lower blue side auton v2 (Pedro 3)")
public class hardautonlowerbluesidev2 extends OpMode {

    private static final double TURN_TOLERANCE_RAD = Math.toRadians(2.0);

    private enum AutoState {
        PATH1,
        PATH2,
        PATH3,
        PATH4,
        PATH5,
        PATH6,
        PATH7,
        PATH8,
        PATH9,
        PATH10,
        PATH11,
        PATH12,
        PATH13,
        COMPLETE
    }

    private Follower follower;
    private final Path[] paths = new Path[12];
    private AutoState autoState = AutoState.PATH1;
    private double targetTurnHeading = 0.0;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(117, 9, Math.toRadians(90));

    private static final Pose DRIVE_START_POSE =
            new Pose(103, 30, Math.toRadians(-90));

    private static final Pose TARGET_POSE =
            new Pose(94, 13, Math.toRadians(-90));

    private static final Pose FOURTH_POSE =
            new Pose(85, 29, Math.toRadians(90));

    private static final Pose FIFTH_POSE =
            new Pose(115, 19, Math.toRadians(90));

    private static final Pose SIXTH_POSE =
            new Pose(121, 131, Math.toRadians(0));

    private static final Pose SEVENTH_POSE =
            new Pose(121, 131, Math.toRadians(-125));

    private static final Pose EIGHTH_POSE =
            new Pose(107, 41, Math.toRadians(0));

    private static final Pose NINTH_POSE =
            new Pose(112, 101, Math.toRadians(0));

    private static final Pose TENTH_POSE =
            new Pose(85, 114, Math.toRadians(-90));

    private static final Pose ELEVENTH_POSE =
            new Pose(128, 94, Math.toRadians(0));

    private static final Pose TWELFTH_POSE =
            new Pose(120, 94, Math.toRadians(-90));

    private static final Pose EIGHTEENTH_POSE =
            new Pose(128, 47.484, Math.toRadians(-90));

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        buildPaths();

        autoState = AutoState.PATH1;

        telemetry.addLine("Autonomous ready");
        telemetry.update();
    }

    @Override
    public void start() {
        autoState = AutoState.PATH1;
    }

    @Override
    public void loop() {
        follower.update();
        autonomousPathUpdate();

        Pose currentPose = follower.pose();

        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.y());
        telemetry.addData("Heading (degrees)", Math.toDegrees(currentPose.heading()));
        telemetry.addData("State", autoState);
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Follower Busy", follower.isBusy());

        if (autoState == AutoState.COMPLETE) {
            telemetry.addLine("Autonomous complete");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        // No additional cleanup required.
    }

    private void buildPaths() {
        paths[0] = makeConstantPath(START_POSE, DRIVE_START_POSE);
        paths[1] = makeConstantPath(DRIVE_START_POSE, TARGET_POSE);
        paths[2] = makeConstantPath(TARGET_POSE, FOURTH_POSE);
        paths[3] = makeConstantPath(FOURTH_POSE, FIFTH_POSE);
        paths[4] = makeConstantPath(FIFTH_POSE, SIXTH_POSE);
        // SIXTH_POSE -> SEVENTH_POSE has identical (X, Y), so paths[5] is null and turns in place.
        paths[5] = makeConstantPath(SIXTH_POSE, SEVENTH_POSE);
        paths[6] = makeConstantPath(SEVENTH_POSE, EIGHTH_POSE);
        paths[7] = makeConstantPath(EIGHTH_POSE, NINTH_POSE);
        paths[8] = makeConstantPath(NINTH_POSE, TENTH_POSE);
        paths[9] = makeConstantPath(TENTH_POSE, ELEVENTH_POSE);
        paths[10] = makeConstantPath(ELEVENTH_POSE, TWELFTH_POSE);
        paths[11] = makeConstantPath(TWELFTH_POSE, EIGHTEENTH_POSE);
    }

    private Path makeConstantPath(Pose start, Pose end) {
        double dx = end.x() - start.x();
        double dy = end.y() - start.y();
        if (Math.hypot(dx, dy) < 1e-4) {
            return null;
        }
        return line(start, end).constant(start);
    }

    private void startTurnInPlace(double targetHeadingRadians) {
        targetTurnHeading = normalizeRadians(targetHeadingRadians);
        Pose current = follower.pose();
        follower.hold(new Pose(current.x(), current.y(), targetTurnHeading));
    }

    private boolean isTurnFinished(double targetHeadingRadians) {
        double error = Math.abs(normalizeRadians(follower.pose().heading() - targetHeadingRadians));
        return error <= TURN_TOLERANCE_RAD;
    }

    private double normalizeRadians(double angle) {
        double wrapped = (angle + Math.PI) % (2.0 * Math.PI);
        if (wrapped < 0.0) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped - Math.PI;
    }

    private void runStepOrTurn(int pathIndex, double fallbackHeading, AutoState nextState) {
        if (paths[pathIndex] != null) {
            follower.follow(paths[pathIndex]);
        } else {
            startTurnInPlace(fallbackHeading);
        }
        autoState = nextState;
    }

    private boolean isStepComplete(int pathIndex, double targetHeading) {
        if (paths[pathIndex] != null) {
            return !follower.isBusy();
        }
        return isTurnFinished(targetHeading);
    }

    private void autonomousPathUpdate() {
        switch (autoState) {
            case PATH1:
                runStepOrTurn(0, DRIVE_START_POSE.heading(), AutoState.PATH2);
                break;

            case PATH2:
                if (isStepComplete(0, DRIVE_START_POSE.heading())) {
                    runStepOrTurn(1, TARGET_POSE.heading(), AutoState.PATH3);
                }
                break;

            case PATH3:
                if (isStepComplete(1, TARGET_POSE.heading())) {
                    runStepOrTurn(2, FOURTH_POSE.heading(), AutoState.PATH4);
                }
                break;

            case PATH4:
                if (isStepComplete(2, FOURTH_POSE.heading())) {
                    runStepOrTurn(3, FIFTH_POSE.heading(), AutoState.PATH5);
                }
                break;

            case PATH5:
                if (isStepComplete(3, FIFTH_POSE.heading())) {
                    runStepOrTurn(4, SIXTH_POSE.heading(), AutoState.PATH6);
                }
                break;

            case PATH6:
                if (isStepComplete(4, SIXTH_POSE.heading())) {
                    runStepOrTurn(5, SEVENTH_POSE.heading(), AutoState.PATH7);
                }
                break;

            case PATH7:
                if (isStepComplete(5, SEVENTH_POSE.heading())) {
                    runStepOrTurn(6, EIGHTH_POSE.heading(), AutoState.PATH8);
                }
                break;

            case PATH8:
                if (isStepComplete(6, EIGHTH_POSE.heading())) {
                    runStepOrTurn(7, NINTH_POSE.heading(), AutoState.PATH9);
                }
                break;

            case PATH9:
                if (isStepComplete(7, NINTH_POSE.heading())) {
                    runStepOrTurn(8, TENTH_POSE.heading(), AutoState.PATH10);
                }
                break;

            case PATH10:
                if (isStepComplete(8, TENTH_POSE.heading())) {
                    runStepOrTurn(9, ELEVENTH_POSE.heading(), AutoState.PATH11);
                }
                break;

            case PATH11:
                if (isStepComplete(9, ELEVENTH_POSE.heading())) {
                    runStepOrTurn(10, TWELFTH_POSE.heading(), AutoState.PATH12);
                }
                break;

            case PATH12:
                if (isStepComplete(10, TWELFTH_POSE.heading())) {
                    runStepOrTurn(11, EIGHTEENTH_POSE.heading(), AutoState.PATH13);
                }
                break;

            case PATH13:
                if (isStepComplete(11, EIGHTEENTH_POSE.heading())) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Autonomous has finished.
                break;
        }
    }
}