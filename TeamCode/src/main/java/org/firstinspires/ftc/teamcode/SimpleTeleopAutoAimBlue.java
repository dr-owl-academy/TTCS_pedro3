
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

@TeleOp(name = "Simple TeleOp Auto Aim Blue", group = "Traffic Cones")
public class SimpleTeleopAutoAimBlue extends OpMode {

    // ==========================================
    // SETTINGS
    // ==========================================

    private static final double INTAKE_POWER = 0.65;
    private static final double TRIGGER_THRESHOLD = 0.25;

    private static final double FLOWER_UP = 0.0;
    private static final double FLOWER_DOWN = 0.6;

    private static final int POLLEN_SPEED = 1960;
    private static final int NECTAR_SPEED = 1780;

    private static final double POLLEN_HOOD = 0.9950;
    private static final double NECTAR_HOOD = 0.9972;

    private static final double POLLEN_P = 4.5;
    private static final double POLLEN_F = 12.6;

    private static final double NECTAR_P = 5.1;
    private static final double NECTAR_F = 12.27;

    private static final double READY_PERCENT = 0.03;
    private static final double MIN_READY_TOLERANCE = 50;

    private static final int RUMBLE_DURATION = 500;

    // ==========================================
    // HARDWARE
    // ==========================================

    private Follower follower;

    private DcMotor intake;
    private DcMotor transfer;

    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    private Servo leftFlower;
    private Servo rightFlower;

    private Servo turret;
    private Servo pollenHood;
    private Servo nectarHood;

    // ==========================================
    // SHOOTER VARIABLES
    // ==========================================

    private int pollenTarget = 0;
    private int nectarTarget = 0;

    private boolean lastRightTrigger = false;
    private boolean lastLeftTrigger = false;

    private boolean pollenReadyNotified = false;
    private boolean nectarReadyNotified = false;

    // ==========================================
    // AUTO AIM VARIABLES
    // ==========================================

    private boolean autoAiming = false;
    private double aimTurnPower = 0;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void init() {

        // DRIVETRAIN
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(128, 17, Math.toRadians(90)));

        // INTAKE AND TRANSFER
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setPower(0);
        transfer.setPower(0);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // SHOOTERS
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

    private DcMotorEx initShooter(
            String name, double p, double f) {

        DcMotorEx motor =
                hardwareMap.get(DcMotorEx.class, name);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setPower(0);

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(p, 0, 0, f);
        motor.setVelocity(0);

        return motor;
    }

    private Servo initServo(
            String name, Servo.Direction direction) {

        Servo servo = hardwareMap.get(Servo.class, name);
        servo.setDirection(direction);

        return servo;
    }

    // ==========================================
    // START
    // ==========================================

    @Override
    public void start() {

        pollenTarget = 0;
        nectarTarget = 0;

        pollenReadyNotified = false;
        nectarReadyNotified = false;

        lastRightTrigger = false;
        lastLeftTrigger = false;

        setFlowers(FLOWER_UP);

        turret.setPosition(0.50);

        pollenHood.setPosition(POLLEN_HOOD);
        nectarHood.setPosition(NECTAR_HOOD);

        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
    }

    // ==========================================
    // MAIN LOOP
    // ==========================================

    @Override
    public void loop() {

        // ==========================================
        // GAMEPAD 1 - AUTO AIM AND DRIVING
        // ==========================================

        YajatAutoAimer_Blue.updateControls(gamepad1);

        autoAiming = gamepad1.x || gamepad1.y;

        if (autoAiming) {

            Pose robotPose = follower.pose();

            aimTurnPower =
                    YajatAutoAimer_Blue.autoAim(robotPose);

        } else {

            aimTurnPower = -gamepad1.right_stick_x;
        }

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                aimTurnPower
        );

        follower.update();

        // ==========================================
        // GAMEPAD 1 - INTAKE
        // ==========================================

        boolean intakeForward =
                gamepad1.right_trigger > TRIGGER_THRESHOLD;

        boolean intakeReverse =
                gamepad1.left_trigger > TRIGGER_THRESHOLD;

        if (intakeForward == intakeReverse) {

            intake.setPower(0);

        } else {

            intake.setPower(
                    intakeForward ? INTAKE_POWER : -INTAKE_POWER
            );
        }

        // ==========================================
        // GAMEPAD 1 - FLOWERS
        // ==========================================

        if (gamepad1.rightBumperWasPressed()) {

            setFlowers(FLOWER_UP);

        } else if (gamepad1.leftBumperWasPressed()) {

            setFlowers(FLOWER_DOWN);
        }

        // ==========================================
        // GAMEPAD 2 - SHOOTER TRIGGERS
        // ==========================================

        boolean rightTrigger =
                gamepad2.right_trigger > TRIGGER_THRESHOLD;

        boolean leftTrigger =
                gamepad2.left_trigger > TRIGGER_THRESHOLD;

        boolean startPollen =
                rightTrigger && !lastRightTrigger;

        boolean startNectar =
                leftTrigger && !lastLeftTrigger;

        // A stops both shooters
        if (gamepad2.a) {

            pollenTarget = 0;
            nectarTarget = 0;

            pollenReadyNotified = false;
            nectarReadyNotified = false;

        } else {

            // RIGHT TRIGGER starts pollen
            if (startPollen) {

                pollenTarget = POLLEN_SPEED;
                pollenReadyNotified = false;
            }

            // LEFT TRIGGER starts nectar
            if (startNectar) {

                nectarTarget = NECTAR_SPEED;
                nectarReadyNotified = false;
            }
        }

        lastRightTrigger = rightTrigger;
        lastLeftTrigger = leftTrigger;

        pollenShooter.setVelocity(pollenTarget);
        nectarShooter.setVelocity(nectarTarget);

        // ==========================================
        // SHOOTER READY DETECTION
        // ==========================================

        double pollenActual = pollenShooter.getVelocity();
        double nectarActual = nectarShooter.getVelocity();

        double pollenTolerance = Math.max(
                MIN_READY_TOLERANCE,
                pollenTarget * READY_PERCENT
        );

        double nectarTolerance = Math.max(
                MIN_READY_TOLERANCE,
                nectarTarget * READY_PERCENT
        );

        boolean rumbleReady = false;

        if (pollenTarget > 0
                && !pollenReadyNotified
                && Math.abs(pollenActual - pollenTarget)
                <= pollenTolerance) {

            pollenReadyNotified = true;
            rumbleReady = true;
        }

        if (nectarTarget > 0
                && !nectarReadyNotified
                && Math.abs(nectarActual - nectarTarget)
                <= nectarTolerance) {

            nectarReadyNotified = true;
            rumbleReady = true;
        }

        if (rumbleReady) {

            gamepad1.rumble(RUMBLE_DURATION);
            gamepad2.rumble(RUMBLE_DURATION);
        }

        // ==========================================
        // GAMEPAD 2 - TRANSFER
        // ==========================================

        boolean transferUp =
                gamepad2.rightBumperWasPressed();

        boolean transferDown =
                gamepad2.leftBumperWasPressed();

        if (gamepad2.b || (transferUp && transferDown)) {

            transfer.setPower(0);

        } else if (transferUp) {

            transfer.setPower(1);

        } else if (transferDown) {

            transfer.setPower(-1);
        }

        // ==========================================
        // TELEMETRY
        // ==========================================

        Pose currentPose = follower.pose();

        telemetry.addData("Team", "Blue");

        telemetry.addData("Auto Aim Active", autoAiming);

        telemetry.addData(
                "Selected Hive",
                YajatAutoAimer_Blue.getSelectedHiveName()
        );

        telemetry.addData(
                "Aim Turn Power",
                "%.3f", aimTurnPower
        );

        telemetry.addData(
                "Pollen",
                "%.0f actual | %d target",
                pollenActual,
                pollenTarget
        );

        telemetry.addData(
                "Nectar",
                "%.0f actual | %d target",
                nectarActual,
                nectarTarget
        );

        telemetry.addData(
                "Pollen Ready",
                pollenReadyNotified
        );

        telemetry.addData(
                "Nectar Ready",
                nectarReadyNotified
        );

        telemetry.addData(
                "Intake Power",
                "%.2f", intake.getPower()
        );

        telemetry.addData(
                "Transfer Power",
                "%.2f", transfer.getPower()
        );

        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.x());

        telemetry.update();
    }

    // ==========================================
    // FLOWER SERVO HELPER
    // ==========================================

    private void setFlowers(double position) {

        leftFlower.setPosition(position);
        rightFlower.setPosition(position);
    }

    // ==========================================
    // STOP
    // ==========================================

    @Override
    public void stop() {

        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);

        intake.setPower(0);
        transfer.setPower(0);

        follower.stop();
        follower.update();
    }
}
