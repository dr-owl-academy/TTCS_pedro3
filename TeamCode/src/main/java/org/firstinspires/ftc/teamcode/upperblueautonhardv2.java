package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "upper blue side auton v2 (Pedro 3)")
public class upperblueautonhardv2 extends OpMode {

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
        COMPLETE
    }

    private Follower follower;
    private final Path[] paths = new Path[11];
    private AutoState autoState = AutoState.PATH1;

    // =========================================
    // ROBOT POSES (driving + rotating smoothly)
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(99.651, 132.274, Math.toRadians(-90));

    private static final Pose POSE_1 =
            new Pose(99.651, 115.099, Math.toRadians(-1));

    private static final Pose POSE_2 =
            new Pose(125.0, 94.293, Math.toRadians(-108));

    private static final Pose POSE_3 =
            new Pose(105.082, 21.135, Math.toRadians(113));

    private static final Pose POSE_4 =
            new Pose(94.859, 17.045, Math.toRadians(116));

    private static final Pose POSE_5 =
            new Pose(87.208, 32.554, Math.toRadians(70));

    private static final Pose POSE_6 =
            new Pose(115.0, 51.0, Math.toRadians(70));

    private static final Pose POSE_7 =
            new Pose(108.446, 55.198, Math.toRadians(104));

    private static final Pose POSE_8 =
            new Pose(109.051, 86.086, Math.toRadians(104));

    private static final Pose POSE_9 =
            new Pose(109.051, 96.086, Math.toRadians(119));

    private static final Pose POSE_10 =
            new Pose(96.236, 117.378, Math.toRadians(-68));

    private static final Pose END_POSE =
            new Pose(124.840, 47.484, Math.toRadians(-68));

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
        paths[0] = makeLinearPath(START_POSE, POSE_1);
        paths[1] = makeLinearPath(POSE_1, POSE_2);
        paths[2] = makeLinearPath(POSE_2, POSE_3);
        paths[3] = makeLinearPath(POSE_3, POSE_4);
        paths[4] = makeLinearPath(POSE_4, POSE_5);
        paths[5] = makeLinearPath(POSE_5, POSE_6);
        paths[6] = makeLinearPath(POSE_6, POSE_7);
        paths[7] = makeLinearPath(POSE_7, POSE_8);
        paths[8] = makeLinearPath(POSE_8, POSE_9);
        paths[9] = makeLinearPath(POSE_9, POSE_10);
        paths[10] = makeLinearPath(POSE_10, END_POSE);
    }

    private Path makeLinearPath(Pose start, Pose end) {
        return line(start, end).linear(start, end);
    }

    private void autonomousPathUpdate() {
        switch (autoState) {
            case PATH1:
                follower.follow(paths[0]);
                autoState = AutoState.PATH2;
                break;

            case PATH2:
                if (!follower.isBusy()) {
                    follower.follow(paths[1]);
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
                    follower.follow(paths[3]);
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
                    follower.follow(paths[5]);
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
                    follower.follow(paths[7]);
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
                    follower.follow(paths[9]);
                    autoState = AutoState.PATH11;
                }
                break;

            case PATH11:
                if (!follower.isBusy()) {
                    follower.follow(paths[10]);
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Autonomous has finished.
                break;
        }
    }
}
