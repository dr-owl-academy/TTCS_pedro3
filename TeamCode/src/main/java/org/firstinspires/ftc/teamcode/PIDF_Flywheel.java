package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "yajat_pidf_flywheel_tuner")
public class PIDF_Flywheel extends OpMode {

    public DcMotorEx pollenShooter;

    public double curTargetVelocity = 2000;

    // PIDF constants
    public double p = 0.0;
    public double f = 15.58;

    // Step adjustment sensitivity
    public double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    public int stepIndex = 1;

    private TelemetryManager panelsTelemetry;

    // Previous button states
    private boolean previousX = false;
    private boolean previousY = false;
    private boolean previousB = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;
    private boolean previousUp = false;
    private boolean previousDown = false;

    @Override
    public void init() {

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");

        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p, 0, 0, f);

        pollenShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        panelsTelemetry.debug("Init Complete");
        panelsTelemetry.debug("X: Decrease velocity | Y: Increase velocity");
        panelsTelemetry.debug("B: Change step size");
        panelsTelemetry.debug("D-pad Left/Right: F | Up/Down: P");

        panelsTelemetry.update(telemetry);
    }

    @Override
    public void loop() {

        // Read button states
        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean b = gamepad1.b;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        // Adjust target velocity
        if (x && !previousX) {
            curTargetVelocity -= stepSizes[stepIndex];
        }

        if (y && !previousY) {
            curTargetVelocity += stepSizes[stepIndex];
        }

        // Change step size
        if (b && !previousB) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // Adjust F
        if (left && !previousLeft) {
            f -= stepSizes[stepIndex];
        }

        if (right && !previousRight) {
            f += stepSizes[stepIndex];
        }

        // Adjust P
        if (up && !previousUp) {
            p += stepSizes[stepIndex];
        }

        if (down && !previousDown) {
            p -= stepSizes[stepIndex];
        }

        // Update previous button states
        previousX = x;
        previousY = y;
        previousB = b;
        previousLeft = left;
        previousRight = right;
        previousUp = up;
        previousDown = down;

        // Apply PIDF coefficients
        PIDFCoefficients newPIDF = new PIDFCoefficients(p, 0, 0, f);

        pollenShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                newPIDF
        );

        // Set flywheel velocity
        pollenShooter.setVelocity(curTargetVelocity);

        // Gather performance data
        double curVelocity = pollenShooter.getVelocity();
        double error = curTargetVelocity - curVelocity;

        panelsTelemetry.addData("Target Velocity", curTargetVelocity);
        panelsTelemetry.addData("Actual Velocity", curVelocity);
        panelsTelemetry.addData("Velocity Error", error);
        panelsTelemetry.addData("Tuning P", p);
        panelsTelemetry.addData("Tuning F", f);
        panelsTelemetry.addData("Current Step Size", stepSizes[stepIndex]);

        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        pollenShooter.setPower(0);
    }
}