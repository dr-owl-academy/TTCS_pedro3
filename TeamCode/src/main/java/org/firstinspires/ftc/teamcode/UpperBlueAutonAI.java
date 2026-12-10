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

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "DanielSimpleAuton1 (Pedro 3)") //for pedro 3
public class UpperBlueAutonAI extends OpMode {

    private enum AutoState {

        PATH1,
        PATH2,
        DETECT1,

        PATH3,
        PATH4,
        PATH5,
        PATH6,
        PATH7,
        DETECT2,

        PATH8,
        PATH9,
        PATH10,
        PATH11,
        PATH12,
        PATH13,
        PATH14,
        PATH15,
        PATH16,
        DETECT3,

        PATH17,
        PATH18,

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

    private Follower follower;
    private Limelight3A limelight;

    private Path[] paths = new Path[26];

    private AutoState autoState = AutoState.PATH1;

    // =========================================
    // BLUE HIVE CLASSIFIER LABELS
    // =========================================

    private static final String TILT_TOWARDS =
            "0 Tilt Towards Blue";

    private static final String TILT_AWAY =
            "1 Tilt Away Blue";

    // =========================================
    // DANIEL'S ORIGINAL POSES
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
            new Pose(120, 132, Math.toRadians(104));

    private static final Pose FIFTEENTH_POSE =
            new Pose(109.051, 96.086, Math.toRadians(119));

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
    // BLUE GARDEN APPROACH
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

        autoState = AutoState.PATH1;

        telemetry.addLine("Blue Hive Autonomous Ready");
        telemetry.update();
    }

    @Override
    public void start() {

        autoState = AutoState.PATH1;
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
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Follower Busy", follower.isBusy());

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

        // Original paths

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

        // Alternate route 1

        paths[17] = makePath(DRIVE_START_POSE, ALT_POSE);
        paths[18] = makePath(ALT_POSE, FOURTH_POSE);

        // Alternate route 2

        paths[19] = makePath(SEVENTH_POSE, ALT_SECOND_POSE);
        paths[20] = makePath(ALT_SECOND_POSE, DRIVE_START_POSE);

        // Alternate route 3

        paths[21] = makePath(SIXTEENTH_POSE, ALT_THIRD_POSE);
        paths[22] = makePath(ALT_THIRD_POSE, EIGHTEENTH_POSE);

        // Mandatory Blue Garden route

        paths[23] = makePath(
                EIGHTEENTH_POSE,
                GARDEN_CLEARANCE_POSE
        );

        paths[24] = makePath(
                GARDEN_CLEARANCE_POSE,
                BLUE_GARDEN_POSE
        );

        // Return from garden to parking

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

    private void turnInPlaceTo(double targetHeadingRadians) {

        Pose current = follower.pose();
        follower.hold(new Pose(current.x(), current.y(), targetHeadingRadians));
    }

    // =========================================
    // LIMELIGHT DETECTION
    //
    //  1 = TOWARDS BLUE
    //  0 = AWAY BLUE
    // -1 = NO VALID RESULT
    // =========================================

    private int detectHiveTilt() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return -1;
        }

        List<LLResultTypes.ClassifierResult> results =
                result.getClassifierResults();

        if (results == null || results.isEmpty()) {
            return -1;
        }

        LLResultTypes.ClassifierResult best = null;

        double highestConfidence = -1;

        for (LLResultTypes.ClassifierResult classification : results) {

            if (classification.getConfidence() > highestConfidence) {

                highestConfidence =
                        classification.getConfidence();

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
    // SHOOT AFTER GARDEN
    //
    // Daniel's original file did not contain
    // shooter hardware or firing instructions.
    //
    // Put the actual shooter operation here.
    // =========================================

    private void shootAfterGarden() {

        // Shooter operation goes here.
        // No shooter hardware is defined in
        // Daniel's original autonomous code.
    }

    // =========================================
    // AUTONOMOUS STATE MACHINE
    // =========================================

    private void autonomousPathUpdate() {

        switch (autoState) {

            // =================================
            // FIRST HIVE
            // =================================

            case PATH1:

                follower.follow(paths[0]);
                autoState = AutoState.PATH2;

                break;

            case PATH2:

                if (!follower.isBusy()) {
                    autoState = AutoState.DETECT1;
                }

                break;

            case DETECT1: {

                int detection = detectHiveTilt();

                if (detection == -1) {
                    break;
                }

                if (detection == 1) {

                    follower.follow(paths[17]);
                    autoState = AutoState.ALT_PATH_1;

                } else {

                    turnInPlaceTo(Math.toRadians(-1));
                    autoState = AutoState.PATH3;
                }

                break;
            }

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

            // =================================
            // SECOND HIVE
            // =================================

            case PATH6:

                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(113));
                    autoState = AutoState.PATH7;
                }

                break;

            case PATH7:

                if (!follower.isBusy()) {
                    autoState = AutoState.DETECT2;
                }

                break;

            case DETECT2: {

                int detection = detectHiveTilt();

                if (detection == -1) {
                    break;
                }

                if (detection == 1) {

                    follower.follow(paths[19]);
                    autoState = AutoState.ALT_PATH_3;

                } else {

                    follower.follow(paths[6]);
                    autoState = AutoState.PATH8;
                }

                break;
            }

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

            // =================================
            // FIELD ROUTE
            // =================================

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
                    follower.follow(paths[11]);
                    autoState = AutoState.PATH14;
                }

                break;

            case PATH14:

                if (!follower.isBusy()) {
                    follower.follow(paths[12]);
                    autoState = AutoState.PATH15;
                }

                break;

            case PATH15:

                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(119));
                    autoState = AutoState.PATH16;
                }

                break;

            case PATH16:

                if (!follower.isBusy()) {
                    follower.follow(paths[13]);
                    autoState = AutoState.DETECT3;
                }

                break;

            // =================================
            // THIRD HIVE
            // =================================

            case DETECT3: {

                int detection = detectHiveTilt();

                if (detection == -1) {
                    break;
                }

                if (detection == 1) {

                    follower.follow(paths[21]);
                    autoState = AutoState.ALT_PATH_5;

                } else {

                    follower.follow(paths[14]);
                    autoState = AutoState.PATH17;
                }

                break;
            }

            case PATH17:

                if (!follower.isBusy()) {
                    turnInPlaceTo(Math.toRadians(-68));
                    autoState = AutoState.PATH18;
                }

                break;

            case PATH18:

                if (!follower.isBusy()) {

                    // All route options converge here.
                    // This is the PARKING POSE.

                    follower.follow(paths[23]);
                    autoState = AutoState.GARDEN_CLEARANCE;
                }

                break;

            // =================================
            // ALTERNATE ROUTE 1
            // =================================

            case ALT_PATH_1:

                if (!follower.isBusy()) {
                    follower.follow(paths[18]);
                    autoState = AutoState.ALT_PATH_2;
                }

                break;

            case ALT_PATH_2:

                if (!follower.isBusy()) {
                    autoState = AutoState.PATH4;
                }

                break;

            // =================================
            // ALTERNATE ROUTE 2
            // =================================

            case ALT_PATH_3:

                if (!follower.isBusy()) {
                    follower.follow(paths[20]);
                    autoState = AutoState.ALT_PATH_4;
                }

                break;

            case ALT_PATH_4:

                if (!follower.isBusy()) {

                    // This alternate route ends at
                    // THIRTEENTH_POSE.

                    autoState = AutoState.PATH14;
                }

                break;

            // =================================
            // ALTERNATE ROUTE 3
            // =================================

            case ALT_PATH_5:

                if (!follower.isBusy()) {
                    follower.follow(paths[22]);
                    autoState = AutoState.ALT_PATH_6;
                }

                break;

            case ALT_PATH_6:

                if (!follower.isBusy()) {

                    // Alternate route already reaches
                    // the parking pose.

                    follower.follow(paths[23]);
                    autoState = AutoState.GARDEN_CLEARANCE;
                }

                break;

            // =================================
            // BLUE GARDEN VISIT
            // =================================

            case GARDEN_CLEARANCE:

                if (!follower.isBusy()) {

                    follower.follow(paths[6]);
                    autoState = AutoState.GARDEN_APPROACH;
                }

                break;

            case GARDEN_APPROACH:

                if (!follower.isBusy()) {

                    // Garden reached.
                    // Shoot before leaving.

                    shootAfterGarden();

                    autoState = AutoState.RETURN_TO_PARKING;
                }

                break;

            // =================================
            // RETURN TO PARKING
            // =================================

            case RETURN_TO_PARKING:

                if (!follower.isBusy()) {

                    follower.follow(paths[25]);

                    autoState = AutoState.COMPLETE;
                }

                break;

            // =================================
            // FINISH
            // =================================

            case COMPLETE:

                // The robot should now be at
                // EIGHTEENTH_POSE: the parking zone.

                break;
        }
    }
}