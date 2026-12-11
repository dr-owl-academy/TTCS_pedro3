package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "upper red side auton V2 (Pedro 3)")
public class hardautonupperredsidev2 extends OpMode {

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
        PATH19,
        PATH20,
        PATH21,
        PATH22,
        PATH23,
        PATH24,
        PATH25,
        PATH26,
        PATH27,
        PATH28,
        COMPLETE
    }

    private Follower follower;
    private final Path[] paths = new Path[28];
    private AutoState autoState = AutoState.PATH1;
    private double activeTurnHeading = 0.0;
    private boolean activeStepIsTurn = false;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(66.51, 132.45, Math.toRadians(270));

    private static final Pose DRIVE_START_POSE =
            new Pose(57.93, 115.47, Math.toRadians(270));

    private static final Pose TARGET_POSE =
            new Pose(53.74, 124.9, Math.toRadians(114));

    private static final Pose FOURTH_POSE =
            new Pose(19, 30, Math.toRadians(84));

    private static final Pose FIFTH_POSE =
            new Pose(38.69, 121.06, Math.toRadians(0));

    private static final Pose SIXTH_POSE =
            new Pose(30.86, 109.91, Math.toRadians(0));

    private static final Pose TENTH_POSE =
            new Pose(31.72, 45.54, Math.toRadians(0));

    private static final Pose ELEVENTH_POSE =
            new Pose(38.5, 31.06, Math.toRadians(0));

    private static final Pose TWELFTH_POSE =
            new Pose(50.85, 29.67, Math.toRadians(270));

    private static final Pose THIRTEENTH_POSE =
            new Pose(10.48, 10.83, Math.toRadians(270));

    private static final Pose FOURTEENTH_POSE =
            new Pose(10.48, 10.83, Math.toRadians(270));

    private static final Pose FIFTEENTH_POSE =
            new Pose(47.26, 122.98, Math.toRadians(270));

    private static final Pose SIXTEENTH_POSE =
            new Pose(12.48, 27.31, Math.toRadians(0));

    private static final Pose TWENTYTHREE_POSE =
            new Pose(47.26, 122.98, Math.toRadians(0));

    private static final Pose TWENTYFOUR_POSE =
            new Pose(18.55, 47.62, Math.toRadians(180));

    private static final Pose TWENTYFIVE_POSE =
            new Pose(18.55, 47.62, Math.toRadians(70));

    private static final Pose TWENTYSIX_POSE =
            new Pose(45.21, 19.03, Math.toRadians(70));

    private static final Pose TWENTYSEVEN_POSE =
            new Pose(45.21, 19.03, Math.toRadians(0));

    private static final Pose TWENTYEIGHT_POSE =
            new Pose(13.3, 105.16, Math.toRadians(180));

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
        paths[5] = makeConstantPath(SIXTH_POSE, TENTH_POSE);

        paths[9] = makeConstantPath(TENTH_POSE, ELEVENTH_POSE);
        paths[10] = makeConstantPath(ELEVENTH_POSE, TWELFTH_POSE);
        paths[11] = makeConstantPath(TWELFTH_POSE, THIRTEENTH_POSE);
        paths[12] = makeConstantPath(THIRTEENTH_POSE, FOURTEENTH_POSE);
        paths[13] = makeConstantPath(FOURTEENTH_POSE, FIFTEENTH_POSE);
        paths[14] = makeConstantPath(FIFTEENTH_POSE, SIXTEENTH_POSE);
        paths[15] = makeConstantPath(SIXTEENTH_POSE, TWENTYTHREE_POSE);

        paths[22] = makeConstantPath(TWENTYTHREE_POSE, TWENTYFOUR_POSE);
        paths[23] = makeConstantPath(TWENTYFOUR_POSE, TWENTYFIVE_POSE);
        paths[24] = makeConstantPath(TWENTYFIVE_POSE, TWENTYSIX_POSE);
        paths[25] = makeConstantPath(TWENTYSIX_POSE, TWENTYSEVEN_POSE);
        paths[26] = makeConstantPath(TWENTYSEVEN_POSE, TWENTYEIGHT_POSE);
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
                    runPathOrTurn(5, TENTH_POSE.heading(), AutoState.PATH11);
                }
                break;

            case PATH11:
                if (isCurrentStepDone()) {
                    runPathOrTurn(10, TWELFTH_POSE.heading(), AutoState.PATH12);
                }
                break;

            case PATH12:
                if (isCurrentStepDone()) {
                    runPathOrTurn(11, THIRTEENTH_POSE.heading(), AutoState.PATH13);
                }
                break;

            case PATH13:
                if (isCurrentStepDone()) {
                    runPathOrTurn(12, FOURTEENTH_POSE.heading(), AutoState.PATH14);
                }
                break;

            case PATH14:
                if (isCurrentStepDone()) {
                    runPathOrTurn(13, FIFTEENTH_POSE.heading(), AutoState.PATH15);
                }
                break;

            case PATH15:
                if (isCurrentStepDone()) {
                    runPathOrTurn(14, SIXTEENTH_POSE.heading(), AutoState.PATH16);
                }
                break;

            case PATH16:
                if (isCurrentStepDone()) {
                    runPathOrTurn(15, TWENTYTHREE_POSE.heading(), AutoState.PATH23);
                }
                break;

            case PATH23:
                if (isCurrentStepDone()) {
                    runPathOrTurn(22, TWENTYFOUR_POSE.heading(), AutoState.PATH24);
                }
                break;

            case PATH24:
                if (isCurrentStepDone()) {
                    runPathOrTurn(23, TWENTYFIVE_POSE.heading(), AutoState.PATH25);
                }
                break;

            case PATH25:
                if (isCurrentStepDone()) {
                    runPathOrTurn(24, TWENTYSIX_POSE.heading(), AutoState.PATH26);
                }
                break;

            case PATH26:
                if (isCurrentStepDone()) {
                    runPathOrTurn(25, TWENTYSEVEN_POSE.heading(), AutoState.PATH27);
                }
                break;

            case PATH27:
                if (isCurrentStepDone()) {
                    runPathOrTurn(26, TWENTYEIGHT_POSE.heading(), AutoState.PATH28);
                }
                break;

            case PATH28:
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