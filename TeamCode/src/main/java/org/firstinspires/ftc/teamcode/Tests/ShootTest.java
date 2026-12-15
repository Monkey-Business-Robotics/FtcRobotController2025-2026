package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
@TeleOp (name = "Shoot Test")
public class ShootTest extends OpMode {

    private DcMotorEx shooter;
    private DcMotorEx counterShooter;

    public static double FLYWHEEL_VELOCITY = 1315;
    public static double COUNTER_SHOOTER = 6000;

    public void init() {

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RESET_ENCODERS);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        counterShooter = hardwareMap.get(DcMotorEx.class, "counter_shooter");
        counterShooter.setDirection(DcMotorEx.Direction.REVERSE);
        counterShooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        counterShooter.setMode(DcMotorEx.RunMode.RESET_ENCODERS);
        counterShooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        // Simple test: Hold "A" ("X") to spin the front left motors
        if (gamepad1.a) {
            shooter.setVelocity(FLYWHEEL_VELOCITY);
            counterShooter.setVelocity(COUNTER_SHOOTER);
        } else {
            shooter.setVelocity(0);
            counterShooter.setVelocity(0);
        }

        telemetry.addData("TV", FLYWHEEL_VELOCITY);
        telemetry.addData("AV", shooter.getVelocity());
        telemetry.update();
    }
}
