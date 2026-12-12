package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * GAMEPAD 1
 * Left stick: drive and strafe. Right stick X: turn.
 * Tap RT: intake at +0.65. Tap LT: reverse intake at -0.65. X: stop intake.
 * RB / LB: move right flower +0.01 / -0.01; left flower moves oppositely.
 * A and B: unused.
 * D-pad left / right: select pollen P / F. D-pad up / down: increase / decrease that gain.
 * Y: cycle gain step (starts at 0.1, then 1.0, then 0.01). I and D stay at zero.
 *
 * GAMEPAD 2
 * Right stick up/down: trim running pollen target by +/-10 ticks/sec per deflection.
 * Left stick up/down: adjust nectar target by +/-10 ticks/sec per deflection.
 * RT: start pollen at 1850 ticks/sec and clear trim. Track distance changes from there.
 * LT: start nectar at its target speed (initially 1680 ticks/sec). A: stop both shooters.
 * RB / LB: run transfer forward / reverse at full power. B: stop transfer.
 * Y / X: increase / decrease turret position by 0.0014 per press.
 * D-pad up / down: increase / decrease pollen hood position by 0.017.
 * D-pad right / left: increase / decrease nectar hood position by 0.017.
 */
@TeleOp(name = "Traffic Cones Tuning NO PANEL", group = "Traffic Cones")
public class TrafficConesTuningNoPanels extends OpMode {

    private static final double TURRET_START = 0.50;
    private static final double POLLEN_HOOD_START = 0.9133, NECTAR_HOOD_START = 0.9311;
    private static final double LEFT_FLOWER_START = 0.0017, RIGHT_FLOWER_START = 1;
    private static final double TRIGGER_THRESHOLD = 0.25, STICK_THRESHOLD = 0.60;

    private static final double HIVE_X_IN = 84.0;
    private static final double HIVE_Y_IN = 60.0;

    private static final int POLLEN_START_VELOCITY = 1850; // ticks/sec
    private double pollenCurveAtStart;
    private boolean pollenOn;
    private int pollenTrim;
    private double hiveDistanceIn, distanceTarget, pollenCommand;

    private Follower follower;
    private DcMotor intake, transfer;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo leftFlower, rightFlower, turret, pollenHood, nectarHood;

    // Previous analog readings for one action per trigger pull or stick deflection.
    private float lastIntakeForward, lastIntakeReverse;
    private float lastPollenTrigger, lastNectarTrigger;
    private float lastPollenStick, lastNectarStick;

    // Pollen PIDF - adjustable
    private static final double POLLEN_START_P = 2.5;
    private static final double POLLEN_START_F = 13.67;

    // Nectar PIDF - fixed
    private static final double NECTAR_P = 5.1;
    private static final double NECTAR_F = 12.27;

    private static final double[] GAIN_STEPS = {0.01, 0.1, 1.0};
    private int gainStepIndex = 1;
    private boolean tuneF = true;
    private PIDFCoefficients pollenGains;

    private static final double INTAKE_POWER = 0.65;
    private int nectarTarget = 1680; // ticks/sec
    private boolean nectarOn;

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(9, 9, Math.toRadians(90)));

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setPower(0);
        transfer.setPower(0);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pollenShooter = initShooter(
                "pollenShooter", DcMotorSimple.Direction.REVERSE);

        nectarShooter = initShooter(
                "nectarShooter", DcMotorSimple.Direction.REVERSE);

        setPollenGains(POLLEN_START_P, POLLEN_START_F);

        nectarShooter.setVelocityPIDFCoefficients(
                NECTAR_P, 0, 0, NECTAR_F);

        leftFlower = initServo("leftFlower", Servo.Direction.FORWARD);
        rightFlower = initServo("rightFlower", Servo.Direction.REVERSE);
        turret = initServo("turret", Servo.Direction.REVERSE);
        pollenHood = initServo("pollenHood", Servo.Direction.FORWARD);
        nectarHood = initServo("nectarHood", Servo.Direction.FORWARD);

        telemetry.addLine("Start pose: (9 in, 9 in, 90 deg)");
        telemetry.update();
    }

    private DcMotorEx initShooter(String name, DcMotorSimple.Direction direction) {

        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);

        motor.setDirection(direction);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);

        return motor;
    }

    private void setPollenGains(double p, double f) {

        pollenShooter.setVelocityPIDFCoefficients(p, 0, 0, f);

        pollenGains = pollenShooter.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private Servo initServo(String name, Servo.Direction direction) {

        Servo servo = hardwareMap.get(Servo.class, name);
        servo.setDirection(direction);

        return servo;
    }

    @Override
    public void start() {

        turret.setPosition(TURRET_START);
        pollenHood.setPosition(POLLEN_HOOD_START);
        nectarHood.setPosition(NECTAR_HOOD_START);
        leftFlower.setPosition(LEFT_FLOWER_START);
        rightFlower.setPosition(RIGHT_FLOWER_START);

        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();

        lastIntakeForward = gamepad1.right_trigger;
        lastIntakeReverse = gamepad1.left_trigger;

        lastPollenTrigger = gamepad2.right_trigger;
        lastNectarTrigger = gamepad2.left_trigger;

        lastPollenStick = gamepad2.right_stick_y;
        lastNectarStick = gamepad2.left_stick_y;
    }

    @Override
    public void loop() {

        // Robot-centric driving
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);

        follower.update();

        Pose pose = follower.pose();

        updateIntake();
        updateTransfer();
        updatePollenGains();
        updateShooters(pose);
        updateServos();
        showTelemetry(pose);
    }

    private static int step(boolean increase, boolean decrease) {

        return (increase ? 1 : 0) - (decrease ? 1 : 0);
    }

    private static boolean triggerTapped(float now, float previous) {

        return now > TRIGGER_THRESHOLD
                && previous <= TRIGGER_THRESHOLD;
    }

    private static int stickStep(float y, float previousY) {

        return step(
                y < -STICK_THRESHOLD && previousY >= -STICK_THRESHOLD,
                y > STICK_THRESHOLD && previousY <= STICK_THRESHOLD);
    }

    private void updateIntake() {

        float forward = gamepad1.right_trigger;
        float reverse = gamepad1.left_trigger;

        if (gamepad1.x) {

            intake.setPower(0);

        } else if (triggerTapped(forward, lastIntakeForward)) {

            intake.setPower(INTAKE_POWER);

        } else if (triggerTapped(reverse, lastIntakeReverse)) {

            intake.setPower(-INTAKE_POWER);
        }

        lastIntakeForward = forward;
        lastIntakeReverse = reverse;
    }

    private void updateTransfer() {

        boolean forward = gamepad2.rightBumperWasPressed();
        boolean reverse = gamepad2.leftBumperWasPressed();

        if (gamepad2.b) {

            transfer.setPower(0);

        } else if (forward) {

            transfer.setPower(1);

        } else if (reverse) {

            transfer.setPower(-1);
        }
    }

    private void updatePollenGains() {

        if (gamepad1.dpad_left) tuneF = false;
        if (gamepad1.dpad_right) tuneF = true;

        if (gamepad1.yWasPressed()) {

            gainStepIndex = (gainStepIndex + 1) % GAIN_STEPS.length;
        }

        int direction = step(
                gamepad1.dpadUpWasPressed(),
                gamepad1.dpadDownWasPressed());

        if (direction == 0) return;

        double change = direction * GAIN_STEPS[gainStepIndex];

        double p = tuneF
                ? pollenGains.p
                : Math.max(0, pollenGains.p + change);

        double f = tuneF
                ? Math.max(0, pollenGains.f + change)
                : pollenGains.f;

        setPollenGains(p, f);
    }

    private static double pollenSpeedForDistance(double inches) {

        double speed = ((-0.00350856 * inches + 0.842724) * inches
                - 50.21116) * inches + 2739.13089;

        return Double.isFinite(speed)
                ? Math.max(0.0, speed)
                : 0.0;
    }

    private void updateShooters(Pose pose) {

        hiveDistanceIn = Math.hypot(
                HIVE_X_IN - pose.x(),
                HIVE_Y_IN - pose.y());

        distanceTarget = pollenSpeedForDistance(hiveDistanceIn);

        float pollenTrigger = gamepad2.right_trigger;
        float nectarTrigger = gamepad2.left_trigger;

        float pollenStick = gamepad2.right_stick_y;
        float nectarStick = gamepad2.left_stick_y;

        nectarTarget = Math.max(0,
                nectarTarget + 10 * stickStep(nectarStick, lastNectarStick));

        if (gamepad2.a) {

            pollenOn = false;
            nectarOn = false;
            pollenTrim = 0;

        } else {

            if (triggerTapped(pollenTrigger, lastPollenTrigger)) {

                pollenOn = true;
                pollenTrim = 0;
                pollenCurveAtStart = distanceTarget;

            } else if (pollenOn) {

                pollenTrim += 10 * stickStep(
                        pollenStick, lastPollenStick);
            }

            if (triggerTapped(nectarTrigger, lastNectarTrigger)) {

                nectarOn = true;
            }
        }

        lastPollenTrigger = pollenTrigger;
        lastNectarTrigger = nectarTrigger;

        lastPollenStick = pollenStick;
        lastNectarStick = nectarStick;

        if (pollenOn && distanceTarget > 0) {

            if (pollenCurveAtStart == 0.0) {
                pollenCurveAtStart = distanceTarget;
            }

            double distanceAdjustment =
                    distanceTarget - pollenCurveAtStart;

            pollenCommand = Math.max(0.0,
                    POLLEN_START_VELOCITY
                            + distanceAdjustment
                            + pollenTrim);

        } else {

            pollenCommand = 0.0;
        }

        pollenShooter.setVelocity(pollenCommand);
        nectarShooter.setVelocity(nectarOn ? nectarTarget : 0);
    }

    private void updateServos() {

        int flowerStep = step(
                gamepad1.rightBumperWasPressed(),
                gamepad1.leftBumperWasPressed());

        if (flowerStep != 0) {

            double right = rightFlower.getPosition();
            double left = leftFlower.getPosition();

            double delta = Range.clip(
                    0.01 * flowerStep,
                    Math.max(-right, left - 1),
                    Math.min(1 - right, left));

            rightFlower.setPosition(right + delta);
            leftFlower.setPosition(left - delta);
        }

        moveServo(turret, 0.0014 * step(
                gamepad2.yWasPressed(),
                gamepad2.xWasPressed()));

        moveServo(pollenHood, 0.017 * step(
                gamepad2.dpadUpWasPressed(),
                gamepad2.dpadDownWasPressed()));

        moveServo(nectarHood, 0.017 * step(
                gamepad2.dpadRightWasPressed(),
                gamepad2.dpadLeftWasPressed()));
    }

    private static void moveServo(Servo servo, double delta) {

        if (delta != 0) {

            servo.setPosition(
                    Range.clip(servo.getPosition() + delta, 0, 1));
        }
    }

    private void showTelemetry(Pose pose) {

        double pollenActual = pollenShooter.getVelocity();
        double nectarActual = nectarShooter.getVelocity();

        telemetry.addData("Pose (X, Y, heading)",
                "%.2f in, %.2f in, %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));

        telemetry.addData("intake power",
                "%.2f", intake.getPower());

        telemetry.addData("transfer power",
                "%.2f", transfer.getPower());

        telemetry.addData("Blue audience hive",
                "%.2f in | cubic %.0f ticks/sec",
                hiveDistanceIn, distanceTarget);

        telemetry.addData("pollenShooter (ticks/sec)",
                "%s | %.0f actual | %.0f commanded",
                pollenOn ? "ON" : "OFF",
                pollenActual, pollenCommand);

        telemetry.addData("Pollen trim",
                "%+d ticks/sec", pollenTrim);

        telemetry.addData("nectarShooter (ticks/sec)",
                "%.0f actual | %d target | %s",
                nectarActual, nectarTarget,
                nectarOn ? "ON" : "OFF");

        telemetry.addData("Gamepad 1 tuning",
                "pollen | %s | step %.2f",
                tuneF ? "F" : "P",
                GAIN_STEPS[gainStepIndex]);

        telemetry.addData("Pollen gains",
                "P %.3f | F %.3f | I 0 | D 0",
                pollenGains.p, pollenGains.f);

        telemetry.addData("Nectar gains (fixed)",
                "P %.3f | F %.3f | I 0 | D 0",
                NECTAR_P, NECTAR_F);

        telemetry.addData("pollenHood position",
                "%.4f", pollenHood.getPosition());

        telemetry.addData("nectarHood position",
                "%.4f", nectarHood.getPosition());

        telemetry.addData("leftFlower position",
                "%.4f", leftFlower.getPosition());

        telemetry.addData("rightFlower position",
                "%.4f", rightFlower.getPosition());

        telemetry.addData("turret position",
                "%.4f", turret.getPosition());

        telemetry.update();
    }

    @Override
    public void stop() {

        follower.stop();
        follower.update();

        intake.setPower(0);
        transfer.setPower(0);

        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
    }
}