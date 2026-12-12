package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleopCode Turret Blue")
public class TeleopCode_Turret_Blue extends OpMode {

    // STARTING POSITION
    private static final double START_X = 128;
    private static final double START_Y = 47.484;
    private static final double START_HEADING = -90;

    private Follower follower;

    // TURRET AUTO AIMER
    private YajatAutoAimer_Turret_Blue turretAimer;

    // MOTORS
    private DcMotor intake;
    private DcMotorEx transfer;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    // SERVOS
    private Servo leftFlower;
    private Servo rightFlower;
    private Servo pollenHood;
    private Servo nectarHood;

    // FLOWER POSITIONS
    private static final double FLOWER_UP_LEFT = 0.5511;
    private static final double FLOWER_UP_RIGHT = 0.45;

    private static final double FLOWER_DOWN_LEFT = 0.6017;
    private static final double FLOWER_DOWN_RIGHT = 0.4;

    // HOOD POSITIONS
    private static final double POLLEN_HOOD_UP = 1.0;
    private static final double NECTAR_HOOD_UP = 1.0;

    // SHOOTER SPEEDS
    private double pollenSpeed = 0;
    private double nectarSpeed = 0;

    // BUTTON STATES
    private boolean lastA = false;
    private boolean lastRT = false;
    private boolean lastLT = false;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    @Override
    public void init() {

        // PEDRO PATHING 3
        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        // INITIALIZE TURRET AUTO AIMER
        turretAimer = new YajatAutoAimer_Turret_Blue(hardwareMap);

        // MOTORS
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        // SERVOS
        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");

        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // SHOOTER MODES
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // INITIAL SERVO POSITIONS
        setFlowerUp();

        pollenHood.setPosition(POLLEN_HOOD_UP);
        nectarHood.setPosition(NECTAR_HOOD_UP);

        telemetry.addLine("BLUE TURRET TELEOP INITIALIZED");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =====================================
        // GAMEPAD 2 - TURRET AUTO AIM
        // =====================================

        YajatAutoAimer_Turret_Blue.updateControls(gamepad2);

        // =====================================
        // GAMEPAD 1 - ROBOT MOVEMENT
        // =====================================

        // Driver always has full movement and turning control.
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // UPDATE PEDRO
        follower.update();

        // =====================================
        // UPDATE TURRET
        // =====================================

        Pose robotPose = follower.pose();

        // Turret aims only while X or Y is held.
        if (gamepad2.x || gamepad2.y) {
            turretAimer.updateTurret(robotPose);
        }

        // =====================================
        // GAMEPAD 1 - INTAKE
        // =====================================

        if (gamepad1.x) {
            intake.setPower(0);
        }
        else if (gamepad1.left_trigger > 0.1) {
            intake.setPower(-gamepad1.left_trigger);
        }
        else {
            intake.setPower(1.0);
        }

        // =====================================
        // GAMEPAD 1 - FLOWER INTAKE
        // =====================================

        if (gamepad1.dpad_up) {
            setFlowerUp();
        }

        if (gamepad1.dpad_down) {
            setFlowerDown();
        }

        // =====================================
        // GAMEPAD 2 - SHOOTERS
        // =====================================

        // A: STOP BOTH SHOOTERS
        if (gamepad2.a && !lastA) {
            pollenShooter.setVelocity(0);
            nectarShooter.setVelocity(0);
        }

        lastA = gamepad2.a;

        // RT: START POLLEN SHOOTER
        if (gamepad2.right_trigger > 0.1 && !lastRT) {
            pollenShooter.setVelocity(pollenSpeed);
        }

        lastRT = gamepad2.right_trigger > 0.1;

        // LT: START NECTAR SHOOTER
        if (gamepad2.left_trigger > 0.1 && !lastLT) {
            nectarShooter.setVelocity(nectarSpeed);
        }

        lastLT = gamepad2.left_trigger > 0.1;

        // =====================================
        // GAMEPAD 2 - TRANSFER
        // =====================================

        if (gamepad2.b) {
            transfer.setPower(0);
        }
        else if (gamepad2.right_bumper) {
            transfer.setPower(1.0);
        }
        else if (gamepad2.left_bumper) {
            transfer.setPower(-1.0);
        }
        else {
            transfer.setPower(0);
        }

        // =====================================
        // GAMEPAD 2 - NECTAR HOOD
        // =====================================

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

        // =====================================
        // GAMEPAD 2 - POLLEN HOOD
        // =====================================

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

        // =====================================
        // GAMEPAD 2 - SHOOTER SPEED
        // =====================================

        nectarSpeed += -gamepad2.left_stick_y * 2.0;
        pollenSpeed += -gamepad2.right_stick_y * 2.0;

        // =====================================
        // GAMEPAD 2 - STOP FLYWHEELS
        // =====================================

        if (gamepad2.left_stick_button &&
                gamepad2.right_stick_button) {

            pollenShooter.setVelocity(0);
            nectarShooter.setVelocity(0);
        }

        // =====================================
        // TELEMETRY
        // =====================================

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

        telemetry.addData("Pollen Speed", pollenSpeed);
        telemetry.addData("Nectar Speed", nectarSpeed);

        telemetry.update();
    }

    private void setFlowerUp() {
        leftFlower.setPosition(FLOWER_UP_LEFT);
        rightFlower.setPosition(FLOWER_UP_RIGHT);
    }

    private void setFlowerDown() {
        leftFlower.setPosition(FLOWER_DOWN_LEFT);
        rightFlower.setPosition(FLOWER_DOWN_RIGHT);
    }
}