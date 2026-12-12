
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Teleop_code_blue", group = "TeleOp")
public class TeleopCode_blue extends LinearOpMode {

    // BLUE starting pose
    private static final double START_X = 128;
    private static final double START_Y = 34;
    private static final double START_HEADING = Math.toRadians(-90);

    // Mechanism presets
    private static final double INTAKE_POWER = 0.65;
    private static final double FLOWERS_UP = 0.0;
    private static final double FLOWERS_DOWN = 0.6;

    // Shooter target speeds in ticks per second
    private static final double POLLEN_TPS = 1960;
    private static final double NECTAR_TPS = 1780;

    private static final double POLLEN_HOOD_PRESET = 0.9950;
    private static final double NECTAR_HOOD_PRESET = 0.9972;

    // Flywheel adjustment rate
    private static final double FLYWHEEL_ADJUSTMENT = 500.0;

    // Hood adjustment: 5 degrees
    private static final double HOOD_STEP = 5.0 / 180.0;

    private Follower follower;

    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    private Servo leftFlower;
    private Servo rightFlower;
    private Servo pollenHood;
    private Servo nectarHood;

    private boolean pollenRunning = false;
    private boolean nectarRunning = false;

    // Target shooter speeds in TPS
    private double pollenTargetTPS = 0;
    private double nectarTargetTPS = 0;

    private boolean lastHoodUp = false;
    private boolean lastHoodDown = false;
    private boolean lastPollenTrigger = false;
    private boolean lastNectarTrigger = false;

    @Override
    public void runOpMode() {

        // PedroPathing setup
        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                START_HEADING
        ));

        // Hardware mapping
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        pollenShooter = hardwareMap.get(
                DcMotorEx.class, "pollenShooter"
        );

        nectarShooter = hardwareMap.get(
                DcMotorEx.class, "nectarShooter"
        );

        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");

        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // Servo directions
        leftFlower.setDirection(Servo.Direction.FORWARD);
        rightFlower.setDirection(Servo.Direction.REVERSE);

        // Shooter motor modes
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Shooter PIDF
        pollenShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(4.5, 0, 0, 12.6)
        );

        nectarShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(5.1, 0, 0, 12.27)
        );

        // Initial servo positions
        leftFlower.setPosition(FLOWERS_UP);
        rightFlower.setPosition(FLOWERS_UP);

        pollenHood.setPosition(1.0);
        nectarHood.setPosition(1.0);

        telemetry.addLine("Traffic Cones Blue Ready");
        telemetry.addLine("Press START to begin");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================================
            // GAMEPAD 1: DRIVE
            // =========================================

            Pose robotPose = follower.pose();

            double turnPower = -gamepad1.right_stick_x;

            // =========================================
            // GAMEPAD 2: HIVE SELECTION AND AUTO AIM
            // =========================================

            YajatAutoAimer_Blue.updateControls(gamepad2);

            boolean autoAimRequested =
                    gamepad2.x || gamepad2.y;

            // D-pad left/right manually overrides auto aim
            if (gamepad2.dpad_left) {

                turnPower = 0.25;

            } else if (gamepad2.dpad_right) {

                turnPower = -0.25;

            } else if (autoAimRequested) {

                turnPower =
                        YajatAutoAimer_Blue.autoAim(robotPose);
            }

            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    turnPower
            );

            follower.update();

            // =========================================
            // GAMEPAD 1: INTAKE
            // =========================================

            if (gamepad1.right_trigger > 0.1) {

                intake.setPower(INTAKE_POWER);

            } else if (gamepad1.left_trigger > 0.1) {

                intake.setPower(-INTAKE_POWER);

            } else {

                intake.setPower(0);
            }

            // =========================================
            // GAMEPAD 1: FLOWERS
            // =========================================

            if (gamepad1.right_bumper) {

                leftFlower.setPosition(FLOWERS_UP);
                rightFlower.setPosition(FLOWERS_UP);

            } else if (gamepad1.left_bumper) {

                leftFlower.setPosition(FLOWERS_DOWN);
                rightFlower.setPosition(FLOWERS_DOWN);
            }

            // =========================================
            // GAMEPAD 2: FLYWHEEL PRESETS
            // RT = Pollen
            // LT = Nectar
            // =========================================

            if (gamepad2.right_trigger > 0.1
                    && !lastPollenTrigger) {

                pollenRunning = true;

                pollenHood.setPosition(
                        POLLEN_HOOD_PRESET
                );
            }

            if (gamepad2.left_trigger > 0.1
                    && !lastNectarTrigger) {

                nectarRunning = true;

                nectarHood.setPosition(
                        NECTAR_HOOD_PRESET
                );
            }

            lastPollenTrigger =
                    gamepad2.right_trigger > 0.1;

            lastNectarTrigger =
                    gamepad2.left_trigger > 0.1;

            // A OR L3 + R3 stops both flywheels
            if (gamepad2.a ||
                    (gamepad2.left_stick_button
                            && gamepad2.right_stick_button)) {

                pollenRunning = false;
                nectarRunning = false;
            }

            // =========================================
            // GAMEPAD 2: POLLEN SHOOTER
            // Right joystick Y adjusts target TPS
            // =========================================

            if (pollenRunning) {

                pollenTargetTPS =
                        POLLEN_TPS
                                + (-gamepad2.right_stick_y
                                * FLYWHEEL_ADJUSTMENT);

                pollenTargetTPS =
                        Math.max(0, pollenTargetTPS);

                pollenShooter.setVelocity(pollenTargetTPS);

            } else {

                pollenTargetTPS = 0;
                pollenShooter.setVelocity(0);
            }

            // =========================================
            // GAMEPAD 2: NECTAR SHOOTER
            // Left joystick Y adjusts target TPS
            // =========================================

            if (nectarRunning) {

                nectarTargetTPS =
                        NECTAR_TPS
                                + (-gamepad2.left_stick_y
                                * FLYWHEEL_ADJUSTMENT);

                nectarTargetTPS =
                        Math.max(0, nectarTargetTPS);

                nectarShooter.setVelocity(nectarTargetTPS);

            } else {

                nectarTargetTPS = 0;
                nectarShooter.setVelocity(0);
            }

            // =========================================
            // GAMEPAD 2: TRANSFER
            // RB = Up
            // LB = Down
            // B = Stop
            // =========================================

            if (gamepad2.b) {

                transfer.setPower(0);

            } else if (gamepad2.right_bumper) {

                transfer.setPower(1.0);

            } else if (gamepad2.left_bumper) {

                transfer.setPower(-1.0);

            } else {

                transfer.setPower(0);
            }

            // =========================================
            // GAMEPAD 2: HOOD ADJUSTMENT
            // D-pad up/down = 5 degrees
            // =========================================

            if (gamepad2.dpad_up && !lastHoodUp) {

                pollenHood.setPosition(
                        Math.min(
                                1.0,
                                pollenHood.getPosition() + HOOD_STEP
                        )
                );

                nectarHood.setPosition(
                        Math.min(
                                1.0,
                                nectarHood.getPosition() + HOOD_STEP
                        )
                );
            }

            if (gamepad2.dpad_down && !lastHoodDown) {

                pollenHood.setPosition(
                        Math.max(
                                0.0,
                                pollenHood.getPosition() - HOOD_STEP
                        )
                );

                nectarHood.setPosition(
                        Math.max(
                                0.0,
                                nectarHood.getPosition() - HOOD_STEP
                        )
                );
            }

            lastHoodUp = gamepad2.dpad_up;
            lastHoodDown = gamepad2.dpad_down;

            // =========================================
            // TELEMETRY
            // =========================================

            telemetry.addData("Alliance", "Blue");

            telemetry.addData("X", robotPose.x());
            telemetry.addData("Y", robotPose.y());

            telemetry.addData(
                    "Heading",
                    Math.toDegrees(robotPose.heading())
            );

            telemetry.addData(
                    "Selected Hive",
                    YajatAutoAimer_Blue.getSelectedHiveName()
            );

            telemetry.addData(
                    "Auto Aim Active",
                    autoAimRequested
                            && !gamepad2.dpad_left
                            && !gamepad2.dpad_right
            );

            telemetry.addData(
                    "Aim Error",
                    YajatAutoAimer_Blue.getLastCommandedAngle()
            );

            telemetry.addData(
                    "Aim Turn Power",
                    YajatAutoAimer_Blue.getLastTurnPower()
            );

            // Pollen shooter TPS
            telemetry.addData(
                    "Pollen Target TPS",
                    pollenTargetTPS
            );

            telemetry.addData(
                    "Pollen Actual TPS",
                    pollenShooter.getVelocity()
            );

            // Nectar shooter TPS
            telemetry.addData(
                    "Nectar Target TPS",
                    nectarTargetTPS
            );

            telemetry.addData(
                    "Nectar Actual TPS",
                    nectarShooter.getVelocity()
            );

            telemetry.addData("Pollen Running", pollenRunning);
            telemetry.addData("Nectar Running", nectarRunning);

            telemetry.addData(
                    "Pollen Hood",
                    pollenHood.getPosition()
            );

            telemetry.addData(
                    "Nectar Hood",
                    nectarHood.getPosition()
            );

            telemetry.update();
        }

        // Stop motors when OpMode ends
        intake.setPower(0);
        transfer.setPower(0);

        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
    }
}
