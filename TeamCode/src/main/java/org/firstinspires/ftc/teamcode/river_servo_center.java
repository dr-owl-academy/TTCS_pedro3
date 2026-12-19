package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class river_servo_center extends LinearOpMode {
    private Servo turret;
    //   private Servo sorter;
    private Servo rightFlower;
    private Servo leftFlower;
    private Servo pollenHood;
    private Servo nectarHood;

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(Servo.class, "turret");
        // sorter = hardwareMap.get(Servo.class, "sorter");
        //   rightFlower = hardwareMap.get(Servo.class,"rightFlower");
        //  leftFlower = hardwareMap.get(Servo.class, "leftFlower");
        // pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        // nectarHood = hardwareMap.get(Servo.class, "nectarHood");




        turret.setPosition(0);
        //       sorter.setPosition(0);
        //  rightFlower.setPosition(0);
        // leftFlower.setPosition(0);
        // pollenHood.setPosition(0);
        // nectarHood.setPosition(0);

        waitForStart();


        while (opModeIsActive()) {
            turret.setPosition(0.5);
            telemetry.addData("Turret Position", turret.getPosition());
            telemetry.update();

            //       sorter.setPosition(0.5);
            //     telemetry.addData("Sorter Position", sorter.getPosition());
            telemetry.update();

            //  rightFlower.setPosition(0.5);
            // telemetry.addData("rightFlower Position", rightFlower.getPosition());
            telemetry.update();

            // leftFlower.setPosition(0.5);
            //  telemetry.addData("leftFlower Position", leftFlower.getPosition());
            telemetry.update();

            //  pollenHood.setPosition(0.5);
            // telemetry.addData("pollenHood Position", pollenHood.getPosition());
            telemetry.update();

            //  nectarHood.setPosition(0.5);
            // telemetry.addData("nectarHood Position", nectarHood.getPosition());
            telemetry.update();
        }
    }
}