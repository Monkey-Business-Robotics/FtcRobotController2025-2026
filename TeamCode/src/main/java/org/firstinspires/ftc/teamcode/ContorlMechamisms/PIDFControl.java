package org.firstinspires.ftc.teamcode.ContorlMechamisms;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class PIDFControl {

    private final PIDFCoefficients PIDF;
    private double prevError;
    private double integralSum;

    public PIDFControl(PIDFCoefficients PIDF) {
        this.PIDF = PIDF;
    }

    public void reset() {
        this.prevError = 0;
        this.integralSum = 0;
    }

    public double update(double targetPosition, double currentPosition) {
        // Calculate error
//        double error = targetPosition - Math.abs(currentPosition);
        double error = currentPosition - targetPosition;

        // Proportional term
        double proportional = PIDF.p * error;

        // Integral term
        integralSum += error;
        double integral = PIDF.i * integralSum;

        // Derivative term
        double derivative = error - prevError;
        double derivativeTerm = PIDF.d * derivative;

        // Combine PID terms
        double output = PIDF.f + proportional + integral + derivativeTerm;

        // Clamp output to valid motor power range [-1, 1]
        output = Math.max(-1.0, Math.min(1.0, output));

        // Update previous error for the next cycle
        prevError = error;

        return output;
    }
}
