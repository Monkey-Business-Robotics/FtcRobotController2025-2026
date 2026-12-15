
package org.firstinspires.ftc.teamcode.ContorlMechamisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class DePollonator {
    public static double LCOLLECT = 0;
    public static double LRETRACT = 1;
    public static double RRETRACT = 0;
    public static double RCOLLECT = 1;
    public final Servo depollonLeft;
    public final Servo depollonRight;
    public final Telemetry telemetry;

    public DePollonator(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        depollonLeft = hardwareMap.get(Servo.class, "depollen_left");
        depollonRight = hardwareMap.get(Servo.class, "depollen_right");
    }
    public void dePollenLeft(boolean pressed) {
        depollonLeft.setPosition(pressed ? LCOLLECT : LRETRACT);
    }
    public void dePollonRight(boolean pressed) {
        depollonRight.setPosition(pressed ? RCOLLECT : RRETRACT);
    }
}
