package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "upper blue side auton (Pedro 3)")
public class UpperBlueAutonHard extends OpMode {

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
    private final Path[] paths = new Path[17];
    private AutoState autoState = AutoState.PATH1;
    private double activeTurnHeading = 0.0;
    private boolean activeStepIsTurn = false;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(99.651, 132.274, Math.toRadians(-90));

    private static final Pose DRIVE_START_POSE =
            new Pose(99.651, 115.099, Math.toRadians(-90));

    private static final Pose TARGET_POSE =
            new Pose(99.651, 115.099, Math.toRadians(-1));

    private static final Pose FOURTH_POSE =
            new Pose(125, 94.293, Math.toRadians(-1));

    private static final Pose FIFTH_POSE =
            new Pose(125, 94.293, Math.toRadians(-108));

    private static final Pose SIXTH_POSE =
            new Pose(105.082, 21.135, Math.toRadians(-108));

    private static final Pose SEVENTH_POSE =
            new Pose(105.082, 21.135, Math.toRadians(113));

    private static final Pose EIGHTH_POSE =
            new Pose(94.859, 17.045, Math.toRadians(113));

    private static final Pose NINTH_POSE =
            new Pose(94.859, 17.045, Math.toRadians(116));

    private static final Pose TENTH_POSE =
            new Pose(87.208, 32.554, Math.toRadians(116));

    private static final Pose ELEVENTH_POSE =
            new Pose(87.208, 32.554, Math.toRadians(70));

    private static final Pose TWELFTH_POSE =
            new Pose(115, 51, Math.toRadians(70));

    private static final Pose THIRTEENTH_POSE =
            new Pose(108.446, 55.198, Math.toRadians(104));

    private static final Pose FOURTEENTH_POSE =
            new Pose(109.051, 86.086, Math.toRadians(104));

    private static final Pose FIFTEENTH_POSE =
            new Pose(109.051, 96.086, Math.toRadians(119));

    private static final Pose SIXTEENTH_POSE =
            new Pose(96.236, 117.378, Math.toRadians(119));

    private static final Pose SEVENTEENTH_POSE =
            new Pose(96.236, 117.378, Math.toRadians(-68));

    private static final Pose EIGHTEENTH_POSE =
            new Pose(124.840, 47.484, Math.toRadians(-68));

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
        paths[8] = makeConstantPath(NINTH_POSE, TENTH_POSE);
        paths[9] = makeConstantPath(TENTH_POSE, ELEVENTH_POSE);
        paths[10] = makeConstantPath(ELEVENTH_POSE, TWELFTH_POSE);
        paths[11] = makeConstantPath(TWELFTH_POSE, THIRTEENTH_POSE);
        paths[12] = makeConstantPath(THIRTEENTH_POSE, FOURTEENTH_POSE);
        paths[13] = makeConstantPath(FOURTEENTH_POSE, FIFTEENTH_POSE);
        paths[14] = makeConstantPath(FIFTEENTH_POSE, SIXTEENTH_POSE);
        paths[15] = makeConstantPath(SIXTEENTH_POSE, SEVENTEENTH_POSE);
        paths[16] = makeConstantPath(SEVENTEENTH_POSE, EIGHTEENTH_POSE);
    }

    private Path makeConstantPath(Pose start, Pose end) {
        double dx = end.x() - start.x();
        double dy = end.y() - start.y();
        if (Math.hypot(dx, dy) < 1e-4) {
            return null;
        }
        return line(start, end).constant(start);
    }

    private void followPathIfPresent(int pathIndex, AutoState nextState) {
        if (paths[pathIndex] != null) {
            activeStepIsTurn = false;
            follower.follow(paths[pathIndex]);
        }
        autoState = nextState;
    }

    private void beginTurn(double targetHeadingRadians, AutoState nextState) {
        activeStepIsTurn = true;
        activeTurnHeading = normalizeRadians(targetHeadingRadians);
        Pose current = follower.pose();
        follower.hold(new Pose(current.x(), current.y(), activeTurnHeading));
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
                followPathIfPresent(0, AutoState.PATH2);
                break;

            case PATH2:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(-1), AutoState.PATH3);
                }
                break;

            case PATH3:
                if (isCurrentStepDone()) {
                    followPathIfPresent(2, AutoState.PATH4);
                }
                break;

            case PATH4:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(-108), AutoState.PATH5);
                }
                break;

            case PATH5:
                if (isCurrentStepDone()) {
                    followPathIfPresent(4, AutoState.PATH6);
                }
                break;

            case PATH6:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(113), AutoState.PATH7);
                }
                break;

            case PATH7:
                if (isCurrentStepDone()) {
                    followPathIfPresent(6, AutoState.PATH8);
                }
                break;

            case PATH8:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(116), AutoState.PATH9);
                }
                break;

            case PATH9:
                if (isCurrentStepDone()) {
                    followPathIfPresent(8, AutoState.PATH10);
                }
                break;

            case PATH10:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(70), AutoState.PATH11);
                }
                break;

            case PATH11:
                if (isCurrentStepDone()) {
                    followPathIfPresent(10, AutoState.PATH12);
                }
                break;

            case PATH12:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(104), AutoState.PATH13);
                }
                break;

            case PATH13:
                if (isCurrentStepDone()) {
                    followPathIfPresent(12, AutoState.PATH14);
                }
                break;

            case PATH14:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(119), AutoState.PATH15);
                }
                break;

            case PATH15:
                if (isCurrentStepDone()) {
                    followPathIfPresent(14, AutoState.PATH16);
                }
                break;

            case PATH16:
                if (isCurrentStepDone()) {
                    beginTurn(Math.toRadians(-68), AutoState.PATH17);
                }
                break;

            case PATH17:
                if (isCurrentStepDone()) {
                    followPathIfPresent(16, AutoState.PATH18);
                }
                break;

            case PATH18:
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