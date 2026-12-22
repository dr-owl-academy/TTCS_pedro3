
package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "Upper Blue Auton AI")
public class UpperBlueAutonAI extends OpMode {

    // =========================================
    // AUTONOMOUS STATES
    // =========================================

    private enum AutoState {

        START_PATH,

        DETECT1,

        PATH1,
        PATH2,
        PATH3,
        PATH4,
        PATH5,

        DETECT2,

        PATH6,
        PATH7,
        PATH8,
        PATH9,
        PATH10,
        PATH11,
        PATH12,
        PATH13,

        DETECT3,

        PATH14,
        PATH15,
        PATH16,

        ALT_PATH_1,
        ALT_PATH_2,

        ALT_PATH_3,
        ALT_PATH_4,

        ALT_PATH_5,
        ALT_PATH_6,

        GARDEN_CLEARANCE,
        GARDEN_APPROACH,

        SHOOT_AFTER_GARDEN,

        RETURN_TO_PARKING,

        COMPLETE
    }

    // =========================================
    // HARDWARE
    // =========================================

    private Follower follower;

    private Limelight3A limelight;

    private Path[] paths = new Path[26];

    private AutoState autoState = AutoState.START_PATH;

    private boolean pathStarted = false;

    private ElapsedTime detectionTimer = new ElapsedTime();

    private static final double DETECTION_TIMEOUT = 1.5;

    // =========================================
    // LIMELIGHT LABELS
    // =========================================

    private static final String TILT_TOWARDS =
            "0 Tilt Towards Blue";

    private static final String TILT_AWAY =
            "1 Tilt Away Blue";

    // =========================================
    // ORIGINAL POSES
    // =========================================

    private static final Pose START_POSE =
            new Pose(99.651, 132.274, Math.toRadians(-90));

    // FIRST LIMELIGHT DETECTION
    // Facing away from hive

    private static final Pose DRIVE_START_POSE =
            new Pose(99.651, 115.099, Math.toRadians(57.3));

    private static final Pose TARGET_POSE =
            new Pose(99.651, 115.099, Math.toRadians(-1));

    private static final Pose FOURTH_POSE =
            new Pose(125, 94.293, Math.toRadians(-1));

    private static final Pose FIFTH_POSE =
            new Pose(125, 94.293, Math.toRadians(-108));

    private static final Pose SIXTH_POSE =
            new Pose(105.082, 21.135, Math.toRadians(-108));

    // SECOND LIMELIGHT DETECTION
    // Facing away from hive

    private static final Pose SEVENTH_POSE =
            new Pose(105.082, 21.135, Math.toRadians(-56.9));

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
            new Pose(120, 132, Math.toRadians(104));

    // THIRD LIMELIGHT DETECTION
    // Facing away from hive

    private static final Pose FIFTEENTH_POSE =
            new Pose(109.051, 96.086, Math.toRadians(33.0));

    private static final Pose SIXTEENTH_POSE =
            new Pose(96.236, 117.378, Math.toRadians(119));

    private static final Pose SEVENTEENTH_POSE =
            new Pose(96.236, 117.378, Math.toRadians(-68));

    // PARKING POSITION

    private static final Pose EIGHTEENTH_POSE =
            new Pose(124.840, 47.484, Math.toRadians(-68));

    // =========================================
    // ALTERNATE POSES
    // =========================================

    private static final Pose ALT_POSE =
            new Pose(132, 132, Math.toRadians(80));

    private static final Pose ALT_SECOND_POSE =
            new Pose(115, 112.17, Math.toRadians(113));

    private static final Pose ALT_THIRD_POSE =
            new Pose(130, 132, Math.toRadians(20));

    // =========================================
    // BLUE GARDEN
    // =========================================

    private static final Pose GARDEN_CLEARANCE_POSE =
            new Pose(114.55, 20.56, Math.toRadians(-120));

    private static final Pose BLUE_GARDEN_POSE =
            new Pose(132, 134, Math.toRadians(90));

    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(START_POSE);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.pipelineSwitch(0);

        limelight.start();

        buildPaths();

        autoState = AutoState.START_PATH;

        telemetry.addLine("Upper Blue AI Autonomous Ready");

        telemetry.update();
    }

    @Override
    public void start() {

        autoState = AutoState.START_PATH;

        pathStarted = false;

        detectionTimer.reset();
    }

    // =========================================
    // MAIN LOOP
    // =========================================

    @Override
    public void loop() {

        follower.update();

        autonomousPathUpdate();

        Pose currentPose = follower.pose();

        telemetry.addData("X", currentPose.x());

        telemetry.addData("Y", currentPose.y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData("State", autoState);

        telemetry.addData(
                "Follower Busy",
                follower.isBusy()
        );

        telemetry.addData(
                "Follower Mode",
                follower.mode()
        );

        telemetry.addData(
                "Detection Timer",
                detectionTimer.seconds()
        );

        telemetry.update();
    }

    @Override
    public void stop() {

        if (limelight != null) {

            limelight.stop();
        }
    }

    // =========================================
    // BUILD PATHS
    // =========================================

    private void buildPaths() {

        // ORIGINAL ROUTE

        paths[0] = makePath(START_POSE, DRIVE_START_POSE);

        paths[1] = makePath(DRIVE_START_POSE, TARGET_POSE);

        paths[2] = makePath(TARGET_POSE, FOURTH_POSE);

        paths[3] = makePath(FOURTH_POSE, FIFTH_POSE);

        paths[4] = makePath(FIFTH_POSE, SIXTH_POSE);

        paths[5] = makePath(SIXTH_POSE, SEVENTH_POSE);

        paths[6] = makePath(SEVENTH_POSE, EIGHTH_POSE);

        paths[7] = makePath(EIGHTH_POSE, NINTH_POSE);

        paths[8] = makePath(NINTH_POSE, TENTH_POSE);

        paths[9] = makePath(TENTH_POSE, ELEVENTH_POSE);

        paths[10] = makePath(ELEVENTH_POSE, TWELFTH_POSE);

        paths[11] = makePath(TWELFTH_POSE, THIRTEENTH_POSE);

        paths[12] = makePath(THIRTEENTH_POSE, FOURTEENTH_POSE);

        paths[13] = makePath(FOURTEENTH_POSE, FIFTEENTH_POSE);

        paths[14] = makePath(FIFTEENTH_POSE, SIXTEENTH_POSE);

        paths[15] = makePath(SIXTEENTH_POSE, SEVENTEENTH_POSE);

        paths[16] = makePath(SEVENTEENTH_POSE, EIGHTEENTH_POSE);


        // ALTERNATE ROUTE 1

        paths[17] = makePath(DRIVE_START_POSE, ALT_POSE);

        paths[18] = makePath(ALT_POSE, FOURTH_POSE);


        // ALTERNATE ROUTE 2

        paths[19] = makePath(SEVENTH_POSE, ALT_SECOND_POSE);

        paths[20] = makePath(
                ALT_SECOND_POSE,
                THIRTEENTH_POSE
        );


        // ALTERNATE ROUTE 3

        paths[21] = makePath(
                FIFTEENTH_POSE,
                ALT_THIRD_POSE
        );

        paths[22] = makePath(
                ALT_THIRD_POSE,
                EIGHTEENTH_POSE
        );


        // BLUE GARDEN ROUTE

        paths[23] = makePath(
                EIGHTEENTH_POSE,
                GARDEN_CLEARANCE_POSE
        );

        paths[24] = makePath(
                GARDEN_CLEARANCE_POSE,
                BLUE_GARDEN_POSE
        );


        // RETURN TO PARKING

        paths[25] = makePath(
                BLUE_GARDEN_POSE,
                EIGHTEENTH_POSE
        );
    }

    // =========================================
    // PATH BUILDER
    // =========================================

    private Path makePath(Pose start, Pose end) {

        return line(start, end)
                .linear(start, end);
    }

    // =========================================
    // PATH EXECUTION
    // =========================================

    private void runPath(int pathIndex, AutoState nextState) {

        if (!pathStarted) {

            follower.follow(paths[pathIndex]);

            pathStarted = true;

        } else if (!follower.isBusy()) {

            pathStarted = false;

            if (nextState == AutoState.DETECT1 ||
                    nextState == AutoState.DETECT2 ||
                    nextState == AutoState.DETECT3) {

                detectionTimer.reset();
            }

            autoState = nextState;
        }
    }

    // =========================================
    // LIMELIGHT DETECTION
    //
    // 1 = TOWARDS BLUE
    // 0 = AWAY BLUE
    // -1 = NO VALID RESULT
    // =========================================

    private int detectHiveTilt() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {

            telemetry.addData("AI Status", "No valid result");

            return -1;
        }

        List<LLResultTypes.ClassifierResult> results =
                result.getClassifierResults();

        if (results == null || results.isEmpty()) {

            telemetry.addData("AI Status", "No classifications");

            return -1;
        }

        LLResultTypes.ClassifierResult best = null;

        double highestConfidence = -1;

        for (LLResultTypes.ClassifierResult classification : results) {

            if (classification.getConfidence() > highestConfidence) {

                highestConfidence = classification.getConfidence();

                best = classification;
            }
        }

        if (best == null) {

            return -1;
        }

        String label = best.getClassName();

        telemetry.addData("AI Label", label);

        telemetry.addData("AI Confidence", highestConfidence);

        if (label.equalsIgnoreCase(TILT_TOWARDS)) {

            return 1;
        }

        if (label.equalsIgnoreCase(TILT_AWAY)) {

            return 0;
        }

        return -1;
    }

    // =========================================
    // DETECTION WITH TIMEOUT
    // =========================================

    private int getDetectionOrDefault() {

        int detection = detectHiveTilt();

        if (detection != -1) {

            return detection;
        }

        if (detectionTimer.seconds() >= DETECTION_TIMEOUT) {

            telemetry.addData(
                    "AI Status",
                    "Timeout - Using AWAY BLUE"
            );

            return 0;
        }

        return -1;
    }

    // =========================================
    // SHOOTER PLACEHOLDER
    // =========================================

    private void shootAfterGarden() {

        // Shooter hardware and firing instructions
        // have not been defined in the original code.
    }

    // =========================================
    // AUTONOMOUS STATE MACHINE
    // =========================================

    private void autonomousPathUpdate() {

        switch (autoState) {

            // =================================
            // INITIAL MOVEMENT
            // =================================

            case START_PATH:

                runPath(0, AutoState.DETECT1);

                break;


            // =================================
            // FIRST HIVE DETECTION
            // =================================

            case DETECT1: {

                int detection = getDetectionOrDefault();

                if (detection == -1) {

                    break;
                }

                if (detection == 1) {

                    autoState = AutoState.ALT_PATH_1;

                } else {

                    autoState = AutoState.PATH1;
                }

                break;
            }


            // =================================
            // ORIGINAL FIRST ROUTE
            // =================================

            case PATH1:

                runPath(1, AutoState.PATH2);

                break;

            case PATH2:

                runPath(2, AutoState.PATH3);

                break;

            case PATH3:

                runPath(3, AutoState.PATH4);

                break;

            case PATH4:

                runPath(4, AutoState.PATH5);

                break;

            case PATH5:

                runPath(5, AutoState.DETECT2);

                break;


            // =================================
            // SECOND HIVE DETECTION
            // =================================

            case DETECT2: {

                int detection = getDetectionOrDefault();

                if (detection == -1) {

                    break;
                }

                if (detection == 1) {

                    autoState = AutoState.ALT_PATH_3;

                } else {

                    autoState = AutoState.PATH6;
                }

                break;
            }


            // =================================
            // ORIGINAL SECOND ROUTE
            // =================================

            case PATH6:

                runPath(6, AutoState.PATH7);

                break;

            case PATH7:

                runPath(7, AutoState.PATH8);

                break;

            case PATH8:

                runPath(8, AutoState.PATH9);

                break;

            case PATH9:

                runPath(9, AutoState.PATH10);

                break;

            case PATH10:

                runPath(10, AutoState.PATH11);

                break;

            case PATH11:

                runPath(11, AutoState.PATH12);

                break;

            case PATH12:

                runPath(12, AutoState.PATH13);

                break;

            case PATH13:

                runPath(13, AutoState.DETECT3);

                break;


            // =================================
            // THIRD HIVE DETECTION
            // =================================

            case DETECT3: {

                int detection = getDetectionOrDefault();

                if (detection == -1) {

                    break;
                }

                if (detection == 1) {

                    autoState = AutoState.ALT_PATH_5;

                } else {

                    autoState = AutoState.PATH14;
                }

                break;
            }


            // =================================
            // ORIGINAL FINAL ROUTE
            // =================================

            case PATH14:

                runPath(14, AutoState.PATH15);

                break;

            case PATH15:

                runPath(15, AutoState.PATH16);

                break;

            case PATH16:

                runPath(16, AutoState.GARDEN_CLEARANCE);

                break;


            // =================================
            // ALTERNATE ROUTE 1
            // =================================

            case ALT_PATH_1:

                runPath(17, AutoState.ALT_PATH_2);

                break;

            case ALT_PATH_2:

                runPath(18, AutoState.PATH3);

                break;


            // =================================
            // ALTERNATE ROUTE 2
            // =================================

            case ALT_PATH_3:

                runPath(19, AutoState.ALT_PATH_4);

                break;

            case ALT_PATH_4:

                runPath(20, AutoState.PATH12);

                break;


            // =================================
            // ALTERNATE ROUTE 3
            // =================================

            case ALT_PATH_5:

                runPath(21, AutoState.ALT_PATH_6);

                break;

            case ALT_PATH_6:

                runPath(22, AutoState.GARDEN_CLEARANCE);

                break;


            // =================================
            // BLUE GARDEN
            // =================================

            case GARDEN_CLEARANCE:

                runPath(23, AutoState.GARDEN_APPROACH);

                break;

            case GARDEN_APPROACH:

                runPath(24, AutoState.SHOOT_AFTER_GARDEN);

                break;


            // =================================
            // SHOOT AFTER GARDEN
            // =================================

            case SHOOT_AFTER_GARDEN:

                shootAfterGarden();

                autoState = AutoState.RETURN_TO_PARKING;

                break;


            // =================================
            // RETURN TO PARKING
            // =================================

            case RETURN_TO_PARKING:

                runPath(25, AutoState.COMPLETE);

                break;


            // =================================
            // AUTONOMOUS COMPLETE
            // =================================

            case COMPLETE:

                break;
        }
    }
}
