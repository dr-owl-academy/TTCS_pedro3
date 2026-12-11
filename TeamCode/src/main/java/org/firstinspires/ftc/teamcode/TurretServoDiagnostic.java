package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Servo Diagnostic", group = "Traffic Cones")
public class TurretServoDiagnostic extends LinearOpMode {
    private static final double STEP = 0.05;

    private Servo turret;
    private double target;

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(Servo.class, "turret");
        turret.setDirection(Servo.Direction.REVERSE);

        telemetry.addLine("Press START: 0.50 -> 0.60 -> 0.40, one second apart.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        command(0.50, "Center");
        sleep(1000);
        if (isStopRequested()) return;

        command(0.60, "Right");
        sleep(1000);
        if (isStopRequested()) return;

        command(0.40, "Left - manual control ready");

        // Start with the current button states so a held bumper won't cause a jump.
        boolean lastLB = gamepad1.left_bumper;
        boolean lastRB = gamepad1.right_bumper;

        while (opModeIsActive()) {
            boolean lb = gamepad1.left_bumper;
            boolean rb = gamepad1.right_bumper;

            if (lb && !rb && !lastLB) {
                command(target - STEP, "LB - counterclockwise");
            } else if (rb && !lb && !lastRB) {
                command(target + STEP, "RB - clockwise");
            }

            lastLB = lb;
            lastRB = rb;
            idle();
        }
    }

    private void command(double position, String action) {
        target = Range.clip(position, 0.0, 1.0);
        turret.setPosition(target);
        telemetry.addData("Action", action);
        telemetry.addData("Commanded turret position", "%.2f", target);
        telemetry.update();
    }
}