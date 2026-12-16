package org.firstinspires.ftc.TeamCode.auto_red_side;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.TeamCode.MecanumDriver;


@Autonomous(name = "Red NO LAUNCH", group = "Linear Opmode")
public class AutoRedNoLaunch extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();

        /*
         * Set up the mecanum driver for analog control
         */
        MecanumDriver mecanumDriver = new MecanumDriver(hardwareMap, telemetry, this);
        mecanumDriver.setMode(1);

        mecanumDriver.moveY(-250, 0.5);
    }
}
