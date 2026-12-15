
package org.firstinspires.ftc.teamcode.ContorlMechamisms;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Launcher {
    public static double NECTAR_RPM = 3330;
    public static double TICKS_PER_REV = 28.0;
    public static double NECTAR_P = 42, NECTAR_I = 0, NECTAR_D = 0, NECTAR_F = 14;
    public static double INTAKE_POWER = 0.5;
    public static double NECTAR_GATE_CLOSED = 0.80, NECTAR_GATE_OPEN = 0.5;
    public static int AUTO_BALL_COUNT = 4;
    public static double AUTO_SPINUP_TIMEOUT_MS = 8000;
    public static double AUTO_BURST_TIMEOUT_MS = 5000;
    public static double AUTO_FINAL_SHOT_DELAY_MS = 350;

    private final PollenLauncher pollen;
    private final DcMotorEx nectar;
    private final DcMotor intake;
    private final Servo nectarServo;
    private final Telemetry telemetry;
    private boolean lastPollenButton;
    public enum AutoState { IDLE, SPIN_UP, FIRING, FINAL_SHOT_DELAY, COMPLETE, TIMEOUT, FAULT }
    private AutoState autoState = AutoState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int ballsFired, autoCount;

    public Launcher(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        pollen = new PollenLauncher(hardwareMap);
        nectar = hardwareMap.get(DcMotorEx.class, "launcher_n");
        intake = hardwareMap.get(DcMotor.class, "intake");
        nectarServo = hardwareMap.get(Servo.class, "nectar_servo");
        nectar.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        nectar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        nectar.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(NECTAR_P, NECTAR_I, NECTAR_D, NECTAR_F));
        stopAll();
    }

    // Legacy nectar-only call. Prefer the two-argument version for TeleOp.
    public void update(boolean runNectar) { update(false, runNectar); }

    // Call once per TeleOp loop before runLaunchServo().
    public void update(boolean runPollen, boolean runNectar) {
        if (isAutoRunning()) return;
        if (runPollen) pollen.start();
        else if (pollen.isEnabled()) pollen.stop();
        pollen.update();
        nectar.setVelocity(runNectar ? NECTAR_RPM * TICKS_PER_REV / 60.0 : 0);
    }

    // One timed pollen shot per button press; must be ready.
    public void runLaunchServo(boolean pressed) {
        if (!isAutoRunning() && pressed && !lastPollenButton) pollen.launchOne();
        lastPollenButton = pressed;
    }

    public boolean launchPollen(int count) {
        return !isAutoRunning() && pollen.launch(count);
    }
    public void clearPollenFault() { if (!isAutoRunning()) pollen.clearFault(); }
    public void runIntake(boolean forward, boolean reverse) {
        if (isAutoRunning()) return;
        intake.setPower(forward == reverse ? 0 : forward ? INTAKE_POWER : -INTAKE_POWER);
    }
    public void controlGate(boolean pressed) {
        if (isAutoRunning()) return;
        nectarServo.setPosition(pressed ? NECTAR_GATE_OPEN : NECTAR_GATE_CLOSED);
    }
    public double speedP() { return pollen.getRPM(); }
    public double speedN() { return Math.abs(nectar.getVelocity()) * 60.0 / TICKS_PER_REV; }
    public boolean pollenAtSpeed() { return pollen.isReady(); }

    public void startAutoPollen() { startAutoPollen(AUTO_BALL_COUNT); }
    public void startAutoPollen(int count) {
        if (isAutoRunning()) return;
        stopAll();
        if (count < 1 || count > 4 || pollen.hasFault()) {
            autoState = AutoState.FAULT;
            return;
        }
        autoCount = count;
        pollen.start();
        stateTimer.reset();
        autoState = AutoState.SPIN_UP;
    }

    // Call every autonomous loop, alongside follower.update().
    public void updateAuto() {
        if (!isAutoRunning()) return;
        pollen.update();
        if (autoState == AutoState.FIRING) ballsFired = pollen.getShotsCommanded();
        if (pollen.hasFault()) {
            finishAuto(AutoState.FAULT);
            return;
        }
        switch (autoState) {
            case SPIN_UP:
                if (pollen.isReady() && pollen.launch(autoCount)) {
                    ballsFired = pollen.getShotsCommanded();
                    stateTimer.reset();
                    autoState = AutoState.FIRING;
                } else if (stateTimer.milliseconds() >= AUTO_SPINUP_TIMEOUT_MS) {
                    finishAuto(AutoState.TIMEOUT);
                }
                break;
            case FIRING:
                if (!pollen.isBusy()) {
                    stateTimer.reset();
                    autoState = AutoState.FINAL_SHOT_DELAY;
                } else if (stateTimer.milliseconds() >= AUTO_BURST_TIMEOUT_MS) {
                    finishAuto(AutoState.TIMEOUT);
                }
                break;
            case FINAL_SHOT_DELAY:
                if (stateTimer.milliseconds() >= AUTO_FINAL_SHOT_DELAY_MS) {
                    finishAuto(AutoState.COMPLETE);
                }
                break;
            default: break;
        }
    }
    private void finishAuto(AutoState result) {
        pollen.stop();
        autoState = result;
    }
    public void abortAutoPollen() {
        if (isAutoRunning()) finishAuto(AutoState.FAULT);
    }
    public boolean isAutoRunning() {
        return autoState == AutoState.SPIN_UP || autoState == AutoState.FIRING
                || autoState == AutoState.FINAL_SHOT_DELAY;
    }
    public boolean isAutoFinished() {
        return autoState == AutoState.COMPLETE || autoState == AutoState.TIMEOUT || autoState == AutoState.FAULT;
    }
    public boolean didAutoTimeout() { return autoState == AutoState.TIMEOUT; }
    public boolean didAutoSucceed() { return autoState == AutoState.COMPLETE; }
    public int getBallsFired() { return ballsFired; }
    public AutoState getAutoState() { return autoState; }

    public void telemetry() {
        telemetry.addData("Pollen Target RPM", PollenLauncher.POLLEN_TARGET);
        telemetry.addData("Pollen Actual RPM", speedP());
        telemetry.addData("Pollen Ready", pollen.isReady());
        telemetry.addData("Pollen Power", pollen.getPower());
        telemetry.addData("Pollen Status", pollen.getStatus());
        telemetry.addData("Pollen Fault", pollen.hasFault());
        telemetry.addData("Nectar Target RPM", NECTAR_RPM);
        telemetry.addData("Nectar Actual RPM", speedN());
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Auto Shots Commanded", ballsFired);
    }
    public void stopAll() {
        pollen.stop();
        nectar.setVelocity(0);
        intake.setPower(0);
        nectarServo.setPosition(NECTAR_GATE_CLOSED);
        lastPollenButton = false;
        ballsFired = 0;
        autoState = AutoState.IDLE;
    }
}
