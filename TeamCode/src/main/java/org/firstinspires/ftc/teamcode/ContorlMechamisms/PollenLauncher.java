
package org.firstinspires.ftc.teamcode.ContorlMechamisms;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Config
public class PollenLauncher {
    // Dashboard tuning
    public static double POLLEN_TARGET = 2770;
    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 1.0;
    public static double POLLEN_FF = 0.61;
    public static double REFERENCE_VOLTAGE = 12.0;
    public static boolean VOLTAGE_COMPENSATION = true;
    public static double BOOST_POWER = 1.0;
    public static double OVERSPEED_POWER = 0.0;
    public static double POLLEN_BOOST_ON_ERROR = 25;
    public static double POLLEN_BOOST_OFF_ERROR = 15;
    public static double POLLEN_OVERSPEED_ERROR = 50;
    public static double READY_TOLERANCE = 50;
    public static double READY_TIME_MS = 25;
    public static double POLLEN_CLOSED = 0.25;
    public static double POLLEN_OPEN = 0.50;
    public static double POLLEN_GATE_OPEN_MS = 100;
    public static double POLLEN_INTERVAL_MS = 350;
    public static double MIN_GATE_CLOSED_MS = 40;
    public static double MAX_RPM = 3980;
    public static double MIN_VOLTAGE = 6.0;
    public static double SPINUP_TIMEOUT_MS = 8000;

    private final DcMotorEx motor;
    private final Servo gate;
    private final HardwareMap hardwareMap;
    private final ElapsedTime clock = new ElapsedTime();
    private boolean enabled, boosting, ready, gateOpen, fault;
    private int remaining;
    private int shotsCommanded;
    private double burstOpenMs, burstIntervalMs, burstClosedMs;
    private double readySince = -1;
    private double startedAt, lastOpen, lastClose;
    private double rpm, voltage, power;
    private boolean reachedReady;
    private String status = "Stopped";

    public PollenLauncher(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        motor = hardwareMap.get(DcMotorEx.class, "launcher_p");
        gate = hardwareMap.get(Servo.class, "pollen_servo");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        stop();
    }

    // Idempotent: safe to call repeatedly from TeleOp.
    public void start() {
        if (enabled || fault) return;
        enabled = true;
        reachedReady = false;
        startedAt = clock.milliseconds();
        status = "Spinning up";
    }

    // Call once per OpMode loop, including while following paths.
    public void update() {
        double now = clock.milliseconds();
        rpm = Math.abs(motor.getVelocity()) * 60.0 / TICKS_PER_REV / GEAR_RATIO;
        voltage = getBatteryVoltage();
        if (!Double.isFinite(rpm) || rpm >= MAX_RPM || voltage < MIN_VOLTAGE
                || !Double.isFinite(POLLEN_TARGET) || POLLEN_TARGET <= 0
                || POLLEN_TARGET >= MAX_RPM || !Double.isFinite(POLLEN_FF)) {
            fail("RPM / voltage / configuration fault");
            return;
        }
        if (!enabled || fault) return;
        double error = POLLEN_TARGET - rpm;
        double ff = POLLEN_FF;
        if (VOLTAGE_COMPENSATION) ff *= REFERENCE_VOLTAGE / voltage;
        power = calculateBangBang(error, Range.clip(ff, 0, 1));
        if (!Double.isFinite(power)) { fail("Invalid power"); return; }
        power = Range.clip(power, 0, 1);
        motor.setPower(power);

        if (Math.abs(error) <= READY_TOLERANCE) {
            if (readySince < 0) readySince = now;
            ready = now - readySince >= READY_TIME_MS;
        } else {
            readySince = -1;
            ready = false;
        }
        if (ready) reachedReady = true;
        if (!reachedReady && now - startedAt >= SPINUP_TIMEOUT_MS) {
            fail("Spinup timeout");
            return;
        }
        if (gateOpen && now - lastOpen >= burstOpenMs) {
            gate.setPosition(POLLEN_CLOSED);
            gateOpen = false;
            lastClose = now;
        }
        // Only the first shot requires ready RPM. Later shots use fixed timing.
        if (!gateOpen && remaining > 0 && now - lastOpen >= burstIntervalMs
                && now - lastClose >= burstClosedMs) {
            openGate(now);
        }
        status = isBusy() ? "Firing" : ready ? "Ready" : "Recovering / spinning up";
    }

    private double calculateBangBang(double error, double feedforward) {
        if (error >= POLLEN_BOOST_ON_ERROR) boosting = true;
        if (error <= POLLEN_BOOST_OFF_ERROR) boosting = false;
        if (error <= -POLLEN_OVERSPEED_ERROR) {
            boosting = false;
            return OVERSPEED_POWER;
        }
        return boosting ? Math.max(BOOST_POWER, feedforward) : feedforward;
    }

    // Returns true only when the request is accepted.
    public boolean launch(int count) {
        if (count < 1 || count > 4 || !isReady() || isBusy()) return false;
        if (!Double.isFinite(POLLEN_GATE_OPEN_MS) || POLLEN_GATE_OPEN_MS <= 0
                || !Double.isFinite(POLLEN_INTERVAL_MS) || !Double.isFinite(MIN_GATE_CLOSED_MS)
                || MIN_GATE_CLOSED_MS < 0 || POLLEN_INTERVAL_MS < POLLEN_GATE_OPEN_MS + MIN_GATE_CLOSED_MS) return false;
        double now = clock.milliseconds();
        if (now - lastClose < MIN_GATE_CLOSED_MS) return false;
        shotsCommanded = 0;
        burstOpenMs = POLLEN_GATE_OPEN_MS;
        burstIntervalMs = POLLEN_INTERVAL_MS;
        burstClosedMs = MIN_GATE_CLOSED_MS;
        remaining = count;
        openGate(now);
        return true;
    }

    public int getShotsCommanded() { return shotsCommanded; }

    public boolean launchOne() { return launch(1); }
    public boolean launchFour() { return launch(4); }

    private void openGate(double now) {
        gate.setPosition(POLLEN_OPEN);
        gateOpen = true;
        remaining--;
        shotsCommanded++;
        lastOpen = now;
        status = "Firing";
    }

    public void stop() {
        enabled = false;
        boosting = false;
        ready = false;
        readySince = -1;
        remaining = 0;
        gateOpen = false;
        power = 0;
        motor.setPower(0);
        gate.setPosition(POLLEN_CLOSED);
        lastClose = clock.milliseconds();
        status = fault ? "Fault" : "Stopped";
    }

    private void fail(String reason) {
        fault = true;
        stop();
        status = reason;
    }

    public void clearFault() { stop(); fault = false; status = "Stopped"; }
    public boolean isReady() { return enabled && ready && !fault; }
    public boolean isBusy() { return gateOpen || remaining > 0; }
    public boolean hasFault() { return fault; }
    public boolean isEnabled() { return enabled; }
    public double getRPM() { return rpm; }
    public double getPower() { return power; }
    public double getVoltage() { return voltage; }
    public String getStatus() { return status; }

    private double getBatteryVoltage() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0 && Double.isFinite(v)) result = Math.min(result, v);
        }
        return Double.isInfinite(result) ? 0 : result;
    }
}
