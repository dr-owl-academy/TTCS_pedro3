package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "upper blue side auton (Pedro 3)") //for pedro 3
public class UpperBlueAutonHard extends OpMode {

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
    private Path[] paths = new Path[18];
    private AutoState autoState = AutoState.PATH1;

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
        follower = Constants.create(hardwareMap); //
        follower.setPose(START_POSE); //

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
        follower.update(); //
        autonomousPathUpdate();

        Pose currentPose = follower.pose(); //

        telemetry.addData("X", currentPose.x()); //
        telemetry.addData("Y", currentPose.y()); //
        telemetry.addData("Heading (degrees)", Math.toDegrees(currentPose.heading())); //
        telemetry.addData("State", autoState);
        telemetry.addData("Follower Mode", follower.mode()); //
        telemetry.addData("Follower Busy", follower.isBusy()); //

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
        return line(start, end).constant(start); //
    }

    private void turnInPlaceTo(double targetHeadingRadians) {
        Pose current = follower.pose(); //
        follower.hold(new Pose(current.x(), current.y(), targetHeadingRadians)); //
    }

    private void autonomousPathUpdate() {
        switch (autoState) {
            case PATH1:
                follower.follow(paths[0]); //
                autoState = AutoState.PATH2;
                break;

            case PATH2:
                if (!follower.isBusy()) { //
                    turnInPlaceTo(Math.toRadians(-1));
                    autoState = AutoState.PATH3;
                }
                break;

            case PATH3:
                if (!follower.isBusy()) {
                    follower.follow(paths[2]);
                    autoState = AutoState.PATH4;
                }
                break;

            case PATH4:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(-108));
                    autoState = AutoState.PATH5;
                }
                break;

            case PATH5:
                if (!follower.isBusy()) {
                    follower.follow(paths[4]);
                    autoState = AutoState.PATH6;
                }
                break;

            case PATH6:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(113));
                    autoState = AutoState.PATH7;
                }
                break;

            case PATH7:
                if (!follower.isBusy()) {
                    follower.follow(paths[6]);
                    autoState = AutoState.PATH8;
                }
                break;

            case PATH8:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(116));
                    autoState = AutoState.PATH9;
                }
                break;

            case PATH9:
                if (!follower.isBusy()) {
                    follower.follow(paths[8]);
                    autoState = AutoState.PATH10;
                }
                break;

            case PATH10:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(70));
                    autoState = AutoState.PATH11;
                }
                break;

            case PATH11:
                if (!follower.isBusy()) {
                    follower.follow(paths[10]);
                    autoState = AutoState.PATH12;
                }
                break;

            case PATH12:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(104));
                    autoState = AutoState.PATH13;
                }
                break;

            case PATH13:
                if (!follower.isBusy()) {
                    follower.follow(paths[12]);
                    autoState = AutoState.PATH14;
                }
                break;

            case PATH14:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(119));
                    autoState = AutoState.PATH15;
                }
                break;

            case PATH15:
                if (!follower.isBusy()) {
                    follower.follow(paths[14]);
                    autoState = AutoState.PATH16;
                }
                break;

            case PATH16:
                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(-68));
                    autoState = AutoState.PATH17;
                }
                break;

            case PATH17:
                if (!follower.isBusy()) {
                    follower.follow(paths[16]);
                    autoState = AutoState.PATH18;
                }
                break;

            case PATH18:
                if (!follower.isBusy()) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Autonomous has finished.
                break;
        }
    }
}
