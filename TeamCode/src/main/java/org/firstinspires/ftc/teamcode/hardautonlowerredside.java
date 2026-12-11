package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "lower red side auton (Pedro 3)")
public class hardautonlowerredside extends OpMode {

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
        PATH14,
        PATH15,
        PATH16,
        PATH17,
        PATH18,
        COMPLETE
    }

    private Follower follower;
    private final Path[] paths = new Path[18];
    private AutoState autoState = AutoState.PATH1;
    private double activeTurnHeading = 0.0;
    private boolean activeStepIsTurn = false;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(52.77, 8.88, Math.toRadians(90));

    private static final Pose DRIVE_START_POSE =
            new Pose(52.89, 13.74, Math.toRadians(89));

    private static final Pose TARGET_POSE =
            new Pose(14.85, 14.53, Math.toRadians(180));

    private static final Pose FOURTH_POSE =
            new Pose(24.23, 34.31, Math.toRadians(65));

    private static final Pose FIFTH_POSE =
            new Pose(14.39, 47.09, Math.toRadians(128));

    private static final Pose SIXTH_POSE =
            new Pose(44.75, 121.62, Math.toRadians(-112));

    private static final Pose SEVENTH_POSE =
            new Pose(45.43, 128.67, Math.toRadians(84));

    private static final Pose EIGHTH_POSE =
            new Pose(52.53, 108.94, Math.toRadians(110));

    private static final Pose NINTH_POSE =
            new Pose(12.9, 100.58, Math.toRadians(-168));

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        buildPaths();

        autoState = AutoState.PATH1;
        activeStepIsTurn = false;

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
        paths[5] = makeConstantPath(SIXTH_POSE, SEVENTH_POSE);
        paths[6] = makeConstantPath(SEVENTH_POSE, EIGHTH_POSE);
        paths[7] = makeConstantPath(EIGHTH_POSE, NINTH_POSE);
    }

    private Path makeConstantPath(Pose start, Pose end) {
        double dx = end.x() - start.x();
        double dy = end.y() - start.y();
        if (Math.hypot(dx, dy) < 1e-4) {
            return null;
        }
        return line(start, end).constant(start);
    }

    private void runPathOrTurn(int pathIndex, double fallbackHeading, AutoState nextState) {
        if (paths[pathIndex] != null) {
            activeStepIsTurn = false;
            follower.follow(paths[pathIndex]);
        } else {
            activeStepIsTurn = true;
            activeTurnHeading = normalizeRadians(fallbackHeading);
            Pose current = follower.pose();
            follower.hold(new Pose(current.x(), current.y(), activeTurnHeading));
        }
        autoState = nextState;
    }

    private boolean isCurrentStepDone() {
        if (activeStepIsTurn) {
            double error = Math.abs(normalizeRadians(follower.pose().heading() - activeTurnHeading));
            return error <= TURN_TOLERANCE_RAD;
        }
        return !follower.isBusy();
    }

    private double normalizeRadians(double angle) {
        double wrapped = (angle + Math.PI) % (2.0 * Math.PI);
        if (wrapped < 0.0) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped - Math.PI;
    }

    private void autonomousPathUpdate() {
        switch (autoState) {
            case PATH1:
                runPathOrTurn(0, DRIVE_START_POSE.heading(), AutoState.PATH2);
                break;

            case PATH2:
                if (isCurrentStepDone()) {
                    runPathOrTurn(1, TARGET_POSE.heading(), AutoState.PATH3);
                }
                break;

            case PATH3:
                if (isCurrentStepDone()) {
                    runPathOrTurn(2, FOURTH_POSE.heading(), AutoState.PATH4);
                }
                break;

            case PATH4:
                if (isCurrentStepDone()) {
                    runPathOrTurn(3, FIFTH_POSE.heading(), AutoState.PATH5);
                }
                break;

            case PATH5:
                if (isCurrentStepDone()) {
                    runPathOrTurn(4, SIXTH_POSE.heading(), AutoState.PATH6);
                }
                break;

            case PATH6:
                if (isCurrentStepDone()) {
                    runPathOrTurn(5, SEVENTH_POSE.heading(), AutoState.PATH7);
                }
                break;

            case PATH7:
                if (isCurrentStepDone()) {
                    runPathOrTurn(6, EIGHTH_POSE.heading(), AutoState.PATH8);
                }
                break;

            case PATH8:
                if (isCurrentStepDone()) {
                    runPathOrTurn(7, NINTH_POSE.heading(), AutoState.PATH9);
                }
                break;

            case PATH9:
                if (isCurrentStepDone()) {
                    activeStepIsTurn = false;
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Autonomous has finished.
                break;
        }
    }
}