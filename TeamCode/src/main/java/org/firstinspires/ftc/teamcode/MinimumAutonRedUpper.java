
package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Minimum Auton Red Side")
public class MinimumAutonRedUpper extends OpMode {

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
    private final Path[] paths = new Path[1];
    private AutoState autoState = AutoState.PATH1;

    // 22-second start delay
    private ElapsedTime delayTimer = new ElapsedTime();
    private boolean delayStarted = false;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(14, 124, Math.toRadians(-90));

    private static final Pose DRIVE_START_POSE =
            new Pose(14, 105, Math.toRadians(-90));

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

        delayTimer.reset();
        delayStarted = true;
    }

    @Override
    public void loop() {
        follower.update();
        autonomousPathUpdate();

        Pose currentPose = follower.pose();

        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.y());
        telemetry.addData("Heading (degrees)",
                Math.toDegrees(currentPose.heading()));
        telemetry.addData("State", autoState);
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Follower Busy", follower.isBusy());

        if (delayStarted) {
            telemetry.addData("Starting Delay",
                    "%.1f seconds remaining",
                    Math.max(0, 22.0 - delayTimer.seconds()));
        }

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
    }

    private Path makeConstantPath(Pose start, Pose end) {
        return line(start, end).constant(start);
    }

    private void autonomousPathUpdate() {

        // Wait 22 seconds before moving
        if (delayStarted && delayTimer.seconds() < 22.0) {
            return;
        }

        delayStarted = false;

        switch (autoState) {

            case PATH1:
                follower.follow(paths[0]);
                autoState = AutoState.PATH2;
                break;

            case PATH2:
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
