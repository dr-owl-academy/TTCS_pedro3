package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleopCode_blue", group = "TeleOp")
public class TeleopCode_blue extends LinearOpMode {

    // Starting pose for this alliance.
    private static final double START_X = 128;
    private static final double START_Y = 34;
    private static final double START_HEADING = Math.toRadians(-90);

    // Mechanism presets.
    private static final double INTAKE_POWER = 0.65;
    private static final double FLOWERS_UP = 0.0;
    private static final double FLOWERS_DOWN = 0.6;

    private static final double POLLEN_VELOCITY = 1960;
    private static final double NECTAR_VELOCITY = 1780;

    private static final double POLLEN_HOOD_PRESET = 0.9950;
    private static final double NECTAR_HOOD_PRESET = 0.9972;

    // TeleOp Function does not specify a flywheel adjustment rate.
    // Full stick movement changes the target by 500 ticks/second.
    private static final double FLYWHEEL_ADJUSTMENT = 500.0;

    // A 180-degree servo range means 5 degrees is 5/180 of its range.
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

    private boolean lastHoodUp = false;
    private boolean lastHoodDown = false;
    private boolean lastPollenTrigger = false;
    private boolean lastNectarTrigger = false;

    @Override
    public void runOpMode() {

        // Drivetrain / PedroPathing setup.
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, START_HEADING));

        // Hardware mapping.
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        rightFlower = hardwareMap.get(Servo.class, "rightFlower");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // Mechanism directions and modes.
        leftFlower.setDirection(Servo.Direction.FORWARD);
        rightFlower.setDirection(Servo.Direction.REVERSE);

        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(4.5, 0, 0, 12.6)
        );

        nectarShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(5.1, 0, 0, 12.27)
        );}}

        // Initial servo positions.