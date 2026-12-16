package org.firstinspires.ftc.TeamCode.auto_blue_side;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.TeamCode.MecanumDriver;


@Autonomous(name = "Blue NO LAUNCH", group = "Linear Opmode")
public class AutoBlueNoLaunch extends LinearOpMode {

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

        mecanumDriver.moveX(-250, 0.5);
    }
}
