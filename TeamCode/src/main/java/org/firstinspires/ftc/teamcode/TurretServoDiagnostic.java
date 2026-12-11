package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Servo Diagnostic", group = "Traffic Cones")
public class TurretServoDiagnostic extends OpMode {
    private enum Stage { CENTER, RIGHT, MANUAL }

    private Servo turret;
    private final ElapsedTime timer = new ElapsedTime();
    private Stage stage;
    private double position;
    private boolean lastLB, lastRB;

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turret");
        turret.setDirection(Servo.Direction.REVERSE);
        telemetry.addLine("START: center, right, left. Then use Gamepad 1 LB / RB.");
    }

    @Override
    public void start() {
        position = 0.50;
        turret.setPosition(position);
        stage = Stage.CENTER;
        timer.reset();
    }

    @Override
    public void loop() {
        boolean lb = gamepad1.left_bumper;
        boolean rb = gamepad1.right_bumper;

        switch (stage) {
            case CENTER:
                if (timer.seconds() >= 1.0) {
                    position = 0.60;
                    turret.setPosition(position);
                    stage = Stage.RIGHT;
                    timer.reset();
                }
                break;

            case RIGHT:
                if (timer.seconds() >= 1.0) {
                    position = 0.40;
                    turret.setPosition(position);
                    stage = Stage.MANUAL;
                }
                break;

            case MANUAL:
                if (lb && !lastLB && !rb) {
                    position = Range.clip(position - 0.05, 0.0, 1.0);
                    turret.setPosition(position);
                } else if (rb && !lastRB && !lb) {
                    position = Range.clip(position + 0.05, 0.0, 1.0);
                    turret.setPosition(position);
                }
                break;
        }

        lastLB = lb;
        lastRB = rb;

        telemetry.addData("Stage", stage);
        telemetry.addData("Commanded turret position", "%.2f", position);
        telemetry.addData("Gamepad 1 bumpers", "LB %b | RB %b", lb, rb);
    }
}