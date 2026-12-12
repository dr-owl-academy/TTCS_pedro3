
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleopCode Turret Blue")
public class TeleopCode_Turret_Blue extends OpMode {

    private static final double START_X = 128;
    private static final double START_Y = 34;
    private static final double START_HEADING = -90;

    private Follower follower;
    private YajatAutoAimer_Turret_Blue turretAimer;

    private DcMotor intake;
    private DcMotorEx transfer;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    private Servo leftFlower;
    private Servo rightFlower;
    private Servo pollenHood;
    private Servo nectarHood;

    private static final double LEFT_FLOWER_START = 0.0017;
    private static final double RIGHT_FLOWER_START = 1.0;

    private static final double POLLEN_HOOD_UP = 1.0;
    private static final double NECTAR_HOOD_UP = 1.0;

    private double pollenSpeed = 0;
    private double nectarSpeed = 0;

    private boolean lastA = false;
    private boolean lastRT = false;
    private boolean lastLT = false;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        turretAimer = new YajatAutoAimer_Turret_Blue(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");

        leftFlower.setDirection(Servo.Direction.FORWARD);
        rightFlower.setDirection(Servo.Direction.REVERSE);

        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenHood.setPosition(POLLEN_HOOD_UP);
        nectarHood.setPosition(NECTAR_HOOD_UP);

        telemetry.addLine("BLUE TURRET TELEOP INITIALIZED");
        telemetry.update();
    }

    @Override
    public void start() {
        leftFlower.setPosition(LEFT_FLOWER_START);
        rightFlower.setPosition(RIGHT_FLOWER_START);
    }

    @Override
    public void loop() {

        // GAMEPAD 2 - TURRET AUTO AIM
        YajatAutoAimer_Turret_Blue.updateControls(gamepad2);

        // GAMEPAD 1 - ROBOT MOVEMENT
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        follower.update();

        // UPDATE TURRET
        Pose robotPose = follower.pose();

        if (gamepad2.x || gamepad2.y) {
            turretAimer.updateTurret(robotPose);
        }

        // GAMEPAD 1 - INTAKE
        if (gamepad1.x) {
            intake.setPower(0);
        } else if (gamepad1.left_trigger > 0.1) {
            intake.setPower(-gamepad1.left_trigger);
        } else {
            intake.setPower(1.0);
        }

        // GAMEPAD 1 - FLOWER SERVOS
        updateFlowerServos();

        // GAMEPAD 2 - SHOOTERS
        if (gamepad2.a && !lastA) {
            pollenShooter.setVelocity(0);
            nectarShooter.setVelocity(0);
        }

        lastA = gamepad2.a;

        if (gamepad2.right_trigger > 0.1 && !lastRT) {
            pollenShooter.setVelocity(pollenSpeed);
        }

        lastRT = gamepad2.right_trigger > 0.1;

        if (gamepad2.left_trigger > 0.1 && !lastLT) {
            nectarShooter.setVelocity(nectarSpeed);
        }

        lastLT = gamepad2.left_trigger > 0.1;

        // GAMEPAD 2 - TRANSFER
        if (gamepad2.b) {
            transfer.setPower(0);
        } else if (gamepad2.right_bumper) {
            transfer.setPower(1.0);
        } else if (gamepad2.left_bumper) {
            transfer.setPower(-1.0);
        } else {
            transfer.setPower(0);
        }

        // GAMEPAD 2 - NECTAR HOOD
        if (gamepad2.dpad_right && !lastDpadRight) {
            nectarHood.setPosition(
                    Math.min(1.0, nectarHood.getPosition() + 0.017)
            );
        }

        if (gamepad2.dpad_left && !lastDpadLeft) {
            nectarHood.setPosition(
                    Math.max(0.0, nectarHood.getPosition() - 0.017)
            );
        }

        lastDpadRight = gamepad2.dpad_right;
        lastDpadLeft = gamepad2.dpad_left;

        // GAMEPAD 2 - POLLEN HOOD
        if (gamepad2.dpad_up && !lastDpadUp) {
            pollenHood.setPosition(
                    Math.min(1.0, pollenHood.getPosition() + 0.017)
            );
        }

        if (gamepad2.dpad_down && !lastDpadDown) {
            pollenHood.setPosition(
                    Math.max(0.0, pollenHood.getPosition() - 0.017)
            );
        }

        lastDpadUp = gamepad2.dpad_up;
        lastDpadDown = gamepad2.dpad_down;

        // GAMEPAD 2 - SHOOTER SPEED
        nectarSpeed += -gamepad2.left_stick_y * 2.0;
        pollenSpeed += -gamepad2.right_stick_y * 2.0;

        // STOP FLYWHEELS
        if (gamepad2.left_stick_button &&
                gamepad2.right_stick_button) {

            pollenShooter.setVelocity(0);
            nectarShooter.setVelocity(0);
        }

        // TELEMETRY
        telemetry.addData("Team", "BLUE");
        telemetry.addData("X", robotPose.x());
        telemetry.addData("Y", robotPose.y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(robotPose.heading())
        );

        telemetry.addData(
                "Selected Hive",
                YajatAutoAimer_Turret_Blue.getSelectedHiveName()
        );

        telemetry.addData(
                "Aim Error",
                turretAimer.getLastCommandedAngle()
        );

        telemetry.addData(
                "Turret Servo Position",
                turretAimer.getLastTurretPosition()
        );

        telemetry.addData(
                "Turret Auto Aim Active",
                gamepad2.x || gamepad2.y
        );

        telemetry.addData("Left Flower", leftFlower.getPosition());
        telemetry.addData("Right Flower", rightFlower.getPosition());

        telemetry.addData("Pollen Speed", pollenSpeed);
        telemetry.addData("Nectar Speed", nectarSpeed);

        telemetry.update();
    }

    private void updateFlowerServos() {

        int flowerStep =
                (gamepad1.rightBumperWasPressed() ? 1 : 0)
                        - (gamepad1.leftBumperWasPressed() ? 1 : 0);

        if (flowerStep != 0) {

            double right = rightFlower.getPosition();
            double left = leftFlower.getPosition();

            double delta = Range.clip(
                    0.01 * flowerStep,
                    Math.max(-right, left - 1),
                    Math.min(1 - right, left)
            );

            rightFlower.setPosition(right + delta);
            leftFlower.setPosition(left - delta);
        }
    }
}
