package org.firstinspires.ftc.TeamCode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class Launcher {
    DcMotorEx launcher_a;
    DcMotorEx launcher_b;
    DcMotor intake;
    //Servo loading_servo;
    Servo launch_servo;


    Telemetry telemetry;

    public static double LAUNCH_SPEED_CLOSE = 3300;
    public static double LAUNCH_SPEED_FAR = 2500;
    public static double DISTANCE_FAR = 3.5;
    public static double DISTANCE_CLOSE = 1.2;

    public static double LAUNCH_RAMP_OPEN = 0;
    public static double INTAKE_SPEED = 0.8;
    public static int TICKS_TO_RUN_BACK = 25;

    private static int ticks_since_ready_launch = 0;
    private static double ENCODER_TICKS = 28;

    public static PIDCoefficients launch_pid = new PIDCoefficients(0.007, 0, 0);
    private static PIDControl pid_controller = new PIDControl(launch_pid, 0);


    public Launcher(HardwareMap hardwareMap, Telemetry telemetry) {
        launcher_a = hardwareMap.get(DcMotorEx.class, "launch_a");
        launcher_b = hardwareMap.get(DcMotorEx.class, "launch_b");
        intake = hardwareMap.get(DcMotor.class, "intake");

       // loading_servo = hardwareMap.get(Servo.class, "load_servo");
        launch_servo = hardwareMap.get(Servo.class, "launch_servo");

       // loading_servo.setPosition(1);
        launch_servo.setPosition(0.0);

        this.telemetry = telemetry;
    }

    public void stop() {
        launcher_a.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        launcher_a.setPower(0);
        launcher_b.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher_b.setPower(0);
        pid_controller.reset();
        ticks_since_ready_launch = 0;
    }

    public void readyLaunch(double distance) {
        double launch_speed = ((LAUNCH_SPEED_FAR - LAUNCH_SPEED_CLOSE) / (DISTANCE_FAR - DISTANCE_CLOSE)) * (distance - DISTANCE_FAR) + LAUNCH_SPEED_FAR;
        double curr_speed = speed();
        telemetry.addData("target speed", launch_speed);
        telemetry.addData("speed", curr_speed);
        if (ticks_since_ready_launch < TICKS_TO_RUN_BACK) {
            launcher_a.setPower(-1);
            launcher_b.setPower(1);
        } else {
            double power = pid_controller.update(launch_speed, curr_speed);
            telemetry.addData("power", power);
            launcher_a.setPower(-power);
            launcher_b.setPower(power);
        }
        ticks_since_ready_launch ++;
    }

    public void readyLaunchAuto(double distance) {
        double launch_speed = ((LAUNCH_SPEED_FAR - LAUNCH_SPEED_CLOSE) / (DISTANCE_FAR - DISTANCE_CLOSE)) * (distance - DISTANCE_FAR) + LAUNCH_SPEED_FAR;
        double curr_speed = speed();
        telemetry.addData("target speed", launch_speed);
        telemetry.addData("speed", curr_speed);
        double power = pid_controller.update(launch_speed, curr_speed);
        telemetry.addData("power", power);

        launcher_a.setPower(-power);
        launcher_b.setPower(power);
        ticks_since_ready_launch ++;
    }

    public void readyIntake(){
        intake.setPower(INTAKE_SPEED);
    }

    public void launchIfReady() {
        // move loading servo to launch position then back
        launch_servo.setPosition(0.3);
    }

    public void reset() {
        launch_servo.setPosition(0.1);
        telemetry.addData("launch servo pos", launch_servo.getPosition());
    }

    public void StopIntake() {
        intake.setPower(0);
    }

    public double speed() {
        return (-launcher_b.getVelocity() * (60.0 / 28.0));
    }

    public boolean isReady(double dist) {
        double launch_speed = ((LAUNCH_SPEED_FAR - LAUNCH_SPEED_CLOSE) / (DISTANCE_FAR - DISTANCE_CLOSE))
                * (dist - DISTANCE_FAR) + LAUNCH_SPEED_FAR;
        return speed() > (launch_speed - 100);
    }

    public double getPosition() {
        return launcher_b.getCurrentPosition();
    }

}
