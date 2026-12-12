package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * GAMEPAD 1 - DRIVER
 * Left joystick: drive forward, backward and strafe.
 * Right joystick: turn left and right.
 * RT: hold to intake.
 * LT: hold to reverse intake.
 * RB: flower intake UP.
 * LB: flower intake DOWN.
 *
 * GAMEPAD 2 - OPERATOR
 * Y: start pollen shooter at 1960 ticks/sec.
 * X: start nectar shooter at 1780 ticks/sec.
 * A: stop both shooters.
 * RB: transfer up at 100% power.
 * LB: transfer down at 100% power.
 * B: stop transfer.
 */

@TeleOp(name = "Traffic Cones Simple TeleOp", group = "Traffic Cones")
public class TrafficConesSimpleTeleop extends OpMode {

    // INTAKE SETTINGS
    private static final double INTAKE_POWER = 0.65;
    private static final double TRIGGER_THRESHOLD = 0.25;

    // FLOWER POSITIONS
    private static final double FLOWER_UP = 0.0;
    private static final double FLOWER_DOWN = 0.6;

    // POLLEN SETTINGS
    private static final int POLLEN_SPEED = 1960;
    private static final double POLLEN_HOOD = 0.9950;
    private static final double POLLEN_P = 4.5;
    private static final double POLLEN_F = 12.6;

    // NECTAR SETTINGS
    private static final int NECTAR_SPEED = 1780;
    private static final double NECTAR_HOOD = 0.9972;
    private static final double NECTAR_P = 5.1;
    private static final double NECTAR_F = 12.27;

    private Follower follower;

    private DcMotor intake, transfer;
    private DcMotorEx pollenShooter, nectarShooter;

    private Servo leftFlower, rightFlower;
    private Servo turret, pollenHood, nectarHood;

    private int pollenTarget, nectarTarget;

    @Override
    public void init() {

        // DRIVETRAIN
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(9, 9, Math.toRadians(90)));

        // INTAKE AND TRANSFER
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setPower(0);
        transfer.setPower(0);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // SHOOTERS WITH FIXED PIDF
        pollenShooter = initShooter(
                "pollenShooter", POLLEN_P, POLLEN_F);

        nectarShooter = initShooter(
                "nectarShooter", NECTAR_P, NECTAR_F);

        // FLOWER SERVOS
        leftFlower = initServo(
                "leftFlower", Servo.Direction.FORWARD);

        rightFlower = initServo(
                "rightFlower", Servo.Direction.REVERSE);

        // TURRET AND HOODS
        turret = initServo(
                "turret", Servo.Direction.REVERSE);

        pollenHood = initServo(
                "pollenHood", Servo.Direction.FORWARD);

        nectarHood = initServo(
                "nectarHood", Servo.Direction.FORWARD);
    }

    private DcMotorEx initShooter(String name, double p, double f) {

        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        motor.setPower(0);

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motor.setVelocityPIDFCoefficients(p, 0, 0, f);

        motor.setVelocity(0);

        return motor;
    }

    private Servo initServo(String name, Servo.Direction direction) {

        Servo servo = hardwareMap.get(Servo.class, name);

        servo.setDirection(direction);

        return servo;
    }

    @Override
    public void start() {

        // BOTH SHOOTERS START OFF
        pollenTarget = 0;
        nectarTarget = 0;

        // STARTING SERVO POSITIONS
        setFlowers(FLOWER_UP);

        turret.setPosition(0.50);

        pollenHood.setPosition(POLLEN_HOOD);
        nectarHood.setPosition(NECTAR_HOOD);

        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
    }

    @Override
    public void loop() {

        // ==========================================
        // GAMEPAD 1 - DRIVING
        // ==========================================

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);

        follower.update();

        // ==========================================
        // GAMEPAD 1 - INTAKE
        // ==========================================

        boolean forward =
                gamepad1.right_trigger > TRIGGER_THRESHOLD;

        boolean reverse =
                gamepad1.left_trigger > TRIGGER_THRESHOLD;

        // Stop when both triggers or neither trigger is pressed
        if (forward == reverse) {

            intake.setPower(0);

        } else {

            intake.setPower(
                    forward ? INTAKE_POWER : -INTAKE_POWER);
        }

        // ==========================================
        // GAMEPAD 1 - FLOWER INTAKE
        // ==========================================

        boolean flowersUp = gamepad1.rightBumperWasPressed();
        boolean flowersDown = gamepad1.leftBumperWasPressed();

        if (flowersUp) {

            setFlowers(FLOWER_UP);

        } else if (flowersDown) {

            setFlowers(FLOWER_DOWN);
        }

        // ==========================================
        // GAMEPAD 2 - SHOOTERS
        // ==========================================

        boolean startPollen = gamepad2.yWasPressed();
        boolean startNectar = gamepad2.xWasPressed();

        // A stops both shooters
        if (gamepad2.a) {

            pollenTarget = 0;
            nectarTarget = 0;

        } else {

            // Y starts pollen
            if (startPollen) {

                pollenTarget = POLLEN_SPEED;
            }

            // X starts nectar
            if (startNectar) {

                nectarTarget = NECTAR_SPEED;
            }
        }

        pollenShooter.setVelocity(pollenTarget);
        nectarShooter.setVelocity(nectarTarget);

        // ==========================================
        // GAMEPAD 2 - TRANSFER
        // ==========================================

        boolean up = gamepad2.rightBumperWasPressed();
        boolean down = gamepad2.leftBumperWasPressed();

        if (gamepad2.b || (up && down)) {

            transfer.setPower(0);

        } else if (up) {

            transfer.setPower(1);

        } else if (down) {

            transfer.setPower(-1);
        }

        // ==========================================
        // DRIVER STATION TELEMETRY
        // ==========================================

        telemetry.addData("Pollen (ticks/s)",
                "%.0f actual | %d target",
                pollenShooter.getVelocity(),
                pollenTarget);

        telemetry.addData("Nectar (ticks/s)",
                "%.0f actual | %d target",
                nectarShooter.getVelocity(),
                nectarTarget);

        telemetry.addData("Intake power",
                "%.2f", intake.getPower());

        telemetry.addData("Transfer power",
                "%.2f", transfer.getPower());

        telemetry.update();
    }

    // MOVE BOTH FLOWER SERVOS TOGETHER
    private void setFlowers(double position) {

        leftFlower.setPosition(position);
        rightFlower.setPosition(position);
    }

    @Override
    public void stop() {

        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);

        transfer.setPower(0);
        intake.setPower(0);

        follower.stop();
        follower.update();
    }
}