package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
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
 * Left stick: drive and strafe.
 * Right stick X: turn.
 * RT: hold to intake.
 * LT: hold to reverse intake.
 * RB: both flowers UP (0.0).
 * LB: both flowers DOWN (0.6).
 * Y: optimized pollen setting (1960 ticks/sec, hood 0.9950).
 * X: optimized nectar setting (1780 ticks/sec, hood 0.9972).
 * A: toggle PIDF tuning between pollen and nectar.
 * D-pad DOWN: increase P by 0.1.
 * D-pad UP: decrease P by 0.1.
 * D-pad RIGHT: increase F by 0.1.
 * D-pad LEFT: decrease F by 0.1.
 *
 * GAMEPAD 2
 * A: stop both shooters.
 * B: stop transfer.
 * Y: turret right 0.0014 per press.
 * X: turret left 0.0014 per press.
 * RB: transfer up at 100% power.
 * LB: transfer down at 100% power.
 * RT: start pollen shooter at target velocity.
 * LT: start nectar shooter at target velocity.
 * D-pad up/down: pollen hood +/-0.017.
 * D-pad right/left: nectar hood +/-0.017.
 * Left stick up/down: nectar velocity +/-10 ticks/sec.
 * Right stick up/down: pollen velocity +/-10 ticks/sec.
 */

@TeleOp(name = "Traffic Cones Tuning", group = "Traffic Cones")
public class TrafficConesTuning extends OpMode {

    // CONTROL SETTINGS
    private static final double TRIGGER_THRESHOLD = 0.25;
    private static final double STICK_THRESHOLD = 0.60;
    private static final double INTAKE_POWER = 0.65;
    private static final double GAIN_STEP = 0.1;

    // FLOWER INTAKE POSITIONS
    private static final double FLOWER_UP = 0.0;
    private static final double FLOWER_DOWN = 0.6;

    // OPTIMIZED POLLEN SETTING - GAMEPAD 1 Y
    private static final int POLLEN_PRESET_SPEED = 1960;
    private static final double POLLEN_PRESET_HOOD = 0.9950;

    // OPTIMIZED NECTAR SETTING - GAMEPAD 1 X
    private static final int NECTAR_PRESET_SPEED = 1780;
    private static final double NECTAR_PRESET_HOOD = 0.9972;

    // POLLEN PIDF
    private static final double POLLEN_START_P = 4.5;
    private static final double POLLEN_START_F = 12.6;

    // NECTAR PIDF
    private static final double NECTAR_START_P = 5.1;
    private static final double NECTAR_START_F = 12.27;

    // DISABLED DURING PIDF TUNING
    private static final boolean USE_HIVE_DISTANCE = false;

    private static final double HIVE_X_IN = 84.0;
    private static final double HIVE_Y_IN = 60.0;

    private Follower follower;
    private TelemetryManager panels;

    private DcMotor intake, transfer;
    private DcMotorEx pollenShooter, nectarShooter;

    private Servo leftFlower, rightFlower;
    private Servo turret, pollenHood, nectarHood;

    // Independent PIDF coefficients
    private PIDFCoefficients pollenGains;
    private PIDFCoefficients nectarGains;

    private boolean tunePollen = true;

    private boolean pollenOn;
    private boolean nectarOn;

    // STARTING VELOCITIES
    private int pollenTarget = 1960;
    private int nectarTarget = 1850;

    private double pollenCommand;
    private double pollenCurveAtStart;
    private double hiveDistanceIn;

    // Previous trigger and joystick readings
    private float lastPollenTrigger, lastNectarTrigger;
    private float lastPollenStick, lastNectarStick;

    @Override
    public void init() {

        panels = PanelsTelemetry.INSTANCE.getTelemetry();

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

        // SHOOTERS
        pollenShooter = initShooter("pollenShooter");
        nectarShooter = initShooter("nectarShooter");

        pollenGains = applyGains(
                pollenShooter,
                POLLEN_START_P,
                POLLEN_START_F);

        nectarGains = applyGains(
                nectarShooter,
                NECTAR_START_P,
                NECTAR_START_F);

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

        telemetry.addLine("Start pose: (9 in, 9 in, 90 deg)");
        telemetry.update();
    }

    private DcMotorEx initShooter(String name) {

        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);

        return motor;
    }

    private PIDFCoefficients applyGains(
            DcMotorEx motor, double p, double f) {

        motor.setVelocityPIDFCoefficients(p, 0, 0, f);

        return motor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private Servo initServo(String name, Servo.Direction direction) {

        Servo servo = hardwareMap.get(Servo.class, name);

        servo.setDirection(direction);

        return servo;
    }

    @Override
    public void start() {

        // STARTING SERVO POSITIONS
        turret.setPosition(0.50);

        pollenHood.setPosition(0.9133);
        nectarHood.setPosition(0.9311);

        // Both flowers start UP
        setFlowers(FLOWER_UP);

        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();

        lastPollenTrigger = gamepad2.right_trigger;
        lastNectarTrigger = gamepad2.left_trigger;

        lastPollenStick = gamepad2.right_stick_y;
        lastNectarStick = gamepad2.left_stick_y;
    }

    @Override
    public void loop() {

        // ROBOT-CENTRIC DRIVING
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);

        follower.update();

        Pose pose = follower.pose();

        updateIntake();
        updateTransfer();
        updateGains();
        updateShooterInputs();
        updateServos();

        // GAMEPAD 1 Y - OPTIMIZED POLLEN SETTING
        if (gamepad1.yWasPressed() && !gamepad2.a) {

            pollenTarget = POLLEN_PRESET_SPEED;

            pollenHood.setPosition(POLLEN_PRESET_HOOD);

            pollenCurveAtStart = 0.0;

            pollenOn = true;
        }

        // GAMEPAD 1 X - OPTIMIZED NECTAR SETTING
        if (gamepad1.xWasPressed() && !gamepad2.a) {

            nectarTarget = NECTAR_PRESET_SPEED;

            nectarHood.setPosition(NECTAR_PRESET_HOOD);

            nectarOn = true;
        }

        // Distance-based velocity disabled during PIDF tuning
        if (USE_HIVE_DISTANCE) {

            updateShooters(pose);

        } else {

            pollenCommand = pollenOn ? pollenTarget : 0;
        }

        pollenShooter.setVelocity(pollenCommand);

        nectarShooter.setVelocity(
                nectarOn ? nectarTarget : 0);

        showTelemetry(pose);
    }

    private static int step(boolean increase, boolean decrease) {

        return (increase ? 1 : 0) - (decrease ? 1 : 0);
    }

    // GAMEPAD 1 - PRESS AND HOLD INTAKE
    private void updateIntake() {

        boolean forward =
                gamepad1.right_trigger > TRIGGER_THRESHOLD;

        boolean reverse =
                gamepad1.left_trigger > TRIGGER_THRESHOLD;

        intake.setPower(INTAKE_POWER * step(forward, reverse));
    }

    // GAMEPAD 2 - TRANSFER
    private void updateTransfer() {

        boolean up = gamepad2.rightBumperWasPressed();
        boolean down = gamepad2.leftBumperWasPressed();

        if (gamepad2.b || (up && down)) {

            transfer.setPower(0);

        } else if (up) {

            transfer.setPower(1);

        } else if (down) {

            transfer.setPower(-1);
        }
    }

    // GAMEPAD 1 - PIDF TUNING
    private void updateGains() {

        // A toggles between pollen and nectar
        if (gamepad1.aWasPressed()) {

            tunePollen = !tunePollen;
        }

        // D-pad DOWN increases P
        // D-pad UP decreases P
        int pStep = step(
                gamepad1.dpadDownWasPressed(),
                gamepad1.dpadUpWasPressed());

        // D-pad RIGHT increases F
        // D-pad LEFT decreases F
        int fStep = step(
                gamepad1.dpadRightWasPressed(),
                gamepad1.dpadLeftWasPressed());

        if (pStep == 0 && fStep == 0) return;

        PIDFCoefficients gains =
                tunePollen ? pollenGains : nectarGains;

        double p = Math.max(0, gains.p + pStep * GAIN_STEP);

        double f = Math.max(0, gains.f + fStep * GAIN_STEP);

        // Only update the selected shooter
        if (tunePollen) {

            pollenGains = applyGains(pollenShooter, p, f);

        } else {

            nectarGains = applyGains(nectarShooter, p, f);
        }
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

    // GAMEPAD 2 - SHOOTER CONTROLS
    private void updateShooterInputs() {

        float pollenTrigger = gamepad2.right_trigger;
        float nectarTrigger = gamepad2.left_trigger;

        float pollenStick = gamepad2.right_stick_y;
        float nectarStick = gamepad2.left_stick_y;

        // Right joystick adjusts pollen velocity
        pollenTarget = Math.max(0,
                pollenTarget + 10 * stickStep(
                        pollenStick, lastPollenStick));

        // Left joystick adjusts nectar velocity
        nectarTarget = Math.max(0,
                nectarTarget + 10 * stickStep(
                        nectarStick, lastNectarStick));

        // A stops both shooters
        if (gamepad2.a) {

            pollenOn = false;
            nectarOn = false;

        } else {

            // RT starts pollen at target speed
            if (triggerTapped(pollenTrigger, lastPollenTrigger)) {

                pollenOn = true;
                pollenCurveAtStart = 0.0;
            }

            // LT starts nectar at target speed
            if (triggerTapped(nectarTrigger, lastNectarTrigger)) {

                nectarOn = true;
            }
        }

        lastPollenTrigger = pollenTrigger;
        lastNectarTrigger = nectarTrigger;

        lastPollenStick = pollenStick;
        lastNectarStick = nectarStick;
    }

    // DISTANCE REGRESSION - RETAINED FOR LATER USE
    private static double pollenSpeedForDistance(double inches) {

        double speed = ((-0.00350856 * inches + 0.842724) * inches
                - 50.21116) * inches + 2739.13089;

        return Double.isFinite(speed)
                ? Math.max(0.0, speed)
                : 0.0;
    }

    // DISABLED DURING PIDF TUNING
    private void updateShooters(Pose pose) {

        hiveDistanceIn = Math.hypot(
                HIVE_X_IN - pose.x(),
                HIVE_Y_IN - pose.y());

        double distanceTarget =
                pollenSpeedForDistance(hiveDistanceIn);

        if (pollenOn && distanceTarget > 0) {

            if (pollenCurveAtStart == 0.0) {

                pollenCurveAtStart = distanceTarget;
            }

            pollenCommand = Math.max(0.0,
                    pollenTarget
                            + distanceTarget
                            - pollenCurveAtStart);

        } else {

            pollenCommand = 0.0;
        }
    }

    // FLOWER SERVOS
    private void setFlowers(double position) {

        leftFlower.setPosition(position);
        rightFlower.setPosition(position);
    }

    private void updateServos() {

        // GAMEPAD 1 - FLOWER INTAKE
        boolean up = gamepad1.rightBumperWasPressed();
        boolean down = gamepad1.leftBumperWasPressed();

        if (up) {

            setFlowers(FLOWER_UP);

        } else if (down) {

            setFlowers(FLOWER_DOWN);
        }

        // GAMEPAD 2 - TURRET
        moveServo(turret, 0.0014 * step(
                gamepad2.yWasPressed(),
                gamepad2.xWasPressed()));

        // GAMEPAD 2 - POLLEN HOOD
        moveServo(pollenHood, 0.017 * step(
                gamepad2.dpadUpWasPressed(),
                gamepad2.dpadDownWasPressed()));

        // GAMEPAD 2 - NECTAR HOOD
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

        int nectarCommand = nectarOn ? nectarTarget : 0;

        String selected = tunePollen ? "Pollen" : "Nectar";

        // PANELS TELEMETRY
        panels.addData("Tuning", selected);
        panels.addData("Gain step", GAIN_STEP);

        panels.addData("Pollen actual (ticks/s)", pollenActual);

        panels.addData("Pollen commanded (ticks/s)", pollenCommand);

        panels.addData("Pollen error (ticks/s)",
                pollenCommand - pollenActual);

        panels.addData("Pollen P", pollenGains.p);
        panels.addData("Pollen F", pollenGains.f);

        panels.addData("Nectar actual (ticks/s)", nectarActual);

        panels.addData("Nectar commanded (ticks/s)", nectarCommand);

        panels.addData("Nectar error (ticks/s)",
                nectarCommand - nectarActual);

        panels.addData("Nectar P", nectarGains.p);
        panels.addData("Nectar F", nectarGains.f);

        panels.update();

        // DRIVER STATION TELEMETRY
        telemetry.addData("Tuning",
                "%s | A switches | Step %.1f",
                selected, GAIN_STEP);

        telemetry.addLine("P: Down + / Up -   F: Right + / Left -");

        telemetry.addData("Pollen gains",
                "P %.3f | F %.3f | I 0 | D 0",
                pollenGains.p, pollenGains.f);

        telemetry.addData("Nectar gains",
                "P %.3f | F %.3f | I 0 | D 0",
                nectarGains.p, nectarGains.f);

        telemetry.addData("Pollen (ticks/s)",
                "%s | %.0f actual | %d target | %.0f commanded",
                pollenOn ? "ON" : "OFF",
                pollenActual,
                pollenTarget,
                pollenCommand);

        telemetry.addData("Nectar (ticks/s)",
                "%s | %.0f actual | %d target | %d commanded",
                nectarOn ? "ON" : "OFF",
                nectarActual,
                nectarTarget,
                nectarCommand);

        telemetry.addData("Flowers",
                "Left %.1f | Right %.1f",
                leftFlower.getPosition(),
                rightFlower.getPosition());

        telemetry.addData("Intake power",
                "%.2f", intake.getPower());

        telemetry.addData("Transfer power",
                "%.2f", transfer.getPower());

        telemetry.addData("Pollen hood",
                "%.4f", pollenHood.getPosition());

        telemetry.addData("Nectar hood",
                "%.4f", nectarHood.getPosition());

        telemetry.addData("Turret",
                "%.4f", turret.getPosition());

        telemetry.addData("Pose",
                "%.2f in, %.2f in, %.1f deg",
                pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));

        if (USE_HIVE_DISTANCE) {

            telemetry.addData("Hive distance",
                    "%.2f in", hiveDistanceIn);

        } else {

            telemetry.addLine("PIDF tuning | Hive distance OFF");
        }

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