package org.firstinspires.ftc.TeamCode;



import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.TeamCode.pedroPathing.Constants;

@Autonomous(name = "Pedro Path + Limelight Auto", group = "Autonomous")
@Configurable
public class PedroAutonomous extends OpMode {

    private TelemetryManager panelsTelemetry;
    public Follower follower;
    private int pathState;
    private Paths paths;

    // ---------- Limelight + target lock PID ----------
    public static PIDCoefficients targetLockPIDCoeff = new PIDCoefficients(0.020, 0.00074, 0.035);
    private Limelight3A limelight;
    private PIDControl targetLockPID;

    private boolean aimingActive = false;
    private double filteredTx = 0.0;
    private double lastPid = 0.0;

    // UPDATED: relax tolerances + add timeout
    private static final double TX_FILTER_ALPHA = 0.5;
    private static final double TX_TOLERANCE = 0.3;   // was 0.05
    private static final double PID_TOLERANCE = 0.15; // was 0.10

    private static final long MAX_AIM_TIME_MS = 1500; // max time we'll spend aiming
    private final ElapsedTime aimTimer = new ElapsedTime();

    // ---------- Launcher + intake ----------
    private Launcher launcher;
    private DcMotor intakeMotor;

    private static final double INTAKE_POWER = 1.0;

    private final ElapsedTime launcherTimer = new ElapsedTime();
    private boolean launcherActive = false;
    private int launcherPhase = 0;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        // Pedro follower & starting pose
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(52, 8, Math.toRadians(90)));

        // Build paths
        paths = new Paths(follower);

        // Limelight setup
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(4);  // same pipeline as AutoBlue
            limelight.start();
        } catch (Exception e) {
            limelight = null; // if no Limelight on this robot, we just skip aiming
        }

        // Target lock PID
        targetLockPID = new PIDControl(targetLockPIDCoeff, 0.1);

        // Launcher & intake
        launcher = new Launcher(hardwareMap, telemetry);
        intakeMotor = hardwareMap.get(DcMotor.class, "intake"); // change name if needed
        intakeOff();

        pathState = 0;
        launcherActive = false;
        launcherPhase = 0;
        aimingActive = false;

        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void start() {
        pathState = 0;
        launcherActive = false;
        launcherPhase = 0;
        launcherTimer.reset();
        aimingActive = false;
        filteredTx = 0.0;
        lastPid = 0.0;
    }

    @Override
    public void loop() {
        follower.update();
        pathState = autonomousPathUpdate();

        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.getPose().getX());
        panelsTelemetry.debug("Y", follower.getPose().getY());
        panelsTelemetry.debug("Heading", follower.getPose().getHeading());
        panelsTelemetry.update(telemetry);
    }

    // ---------------- PATH DEFINITIONS ----------------
    public static class Paths {

        public PathChain Path1;
        public PathChain Path2;
        public PathChain Path3;
        public PathChain Path4;
        public PathChain Path5;
        public PathChain Path6;
        public PathChain Path7;
        public PathChain Path8;
        public PathChain Path9;
        public PathChain Path10;
        public PathChain Path11;

        public Paths(Follower follower) {
            Path1 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(56.515, 8.224), new Pose(56.690, 17.847))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(116))
                    .build();

            Path2 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(56.690, 17.847), new Pose(39.018, 35.344))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(116), Math.toRadians(180))
                    .build();

            Path3 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(39.018, 35.344), new Pose(7.600, 35.344))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                    .build();

            Path4 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(7.699, 35.344), new Pose(56.865, 17.847))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(112))
                    .build();

            Path5 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(56.865, 17.847), new Pose(39.718, 59.665))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(112), Math.toRadians(180))
                    .build();

            Path6 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(39.718, 59.665), new Pose(8.0, 59.665))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                    .build();

            Path7 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(8.574, 59.665), new Pose(56.865, 17.847))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(116))
                    .build();

            Path8 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(56.865, 17.847), new Pose(40.593, 84.335))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(116), Math.toRadians(180))
                    .build();

            Path9 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(40.593, 84.335), new Pose(14.872, 83.985))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                    .build();

            Path10 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(14.872, 83.985), new Pose(56.690, 17.672))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(116))
                    .build();

            Path11 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(56.690, 17.672), new Pose(20.996, 70.163))
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(116), Math.toRadians(180))
                    .build();
        }
    }

    // ---------------- INTAKE HELPERS ----------------
    private void intakeOn() {
        if (intakeMotor != null) {
            intakeMotor.setPower(INTAKE_POWER);
        }
    }

    private void intakeOff() {
        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
    }

    // ---------------- LAUNCHER STATE MACHINE ----------------
    private void beginLauncherSequence() {
        launcherActive = true;
        launcherPhase = 0;
        launcherTimer.reset();
    }

    private boolean updateLauncherSequence() {
        if (!launcherActive || launcher == null) {
            return true;
        }

        /*
         * Original AutoBlue sequence:
         * launcher.readyLaunchAuto(3.5);
         * sleep(4000);
         * launcher.launchIfReady();
         * sleep(1000);
         * launcher.reset();
         * sleep(2000);
         * launcher.launchIfReady();
         * sleep(1000);
         * launcher.reset();
         * sleep(2000);
         * launcher.launchIfReady();
         * sleep(1000);
         * launcher.stop();
         * launcher.reset();
         */

        switch (launcherPhase) {
            case 0:
                // spin up launcher intake is off
                launcher.readyLaunchAuto(3.0);
                intakeOff();
                launcherTimer.reset();
                launcherPhase = 1;
                break;

            case 1:
                // wait for spin-up
                if (launcherTimer.milliseconds() >= 4000) {
                    launcher.launchIfReady();
                    launcherTimer.reset();
                    launcherPhase = 2;
                }
                break;

            case 2:
                // let first ball shoot
                if (launcherTimer.milliseconds() >= 500) {
                    launcher.reset();
                    launcherTimer.reset();
                    launcherPhase = 3;
                }
                break;

            case 3:
                //small pause before second ball
                if (launcherTimer.milliseconds() >= 2000) {
                    intakeOn();
                    launcherTimer.reset();
                    launcherPhase = 4;
                }
                break;

            case 4:
                if (launcherTimer.milliseconds() >= 30) {
                    intakeOff();
                    launcher.launchIfReady();
                    launcherTimer.reset();
                    launcherPhase = 5;
                }
                break;

            case 5:
                //let second ball shoot
                if (launcherTimer.milliseconds() >= 500) {
                    launcher.reset();
                    launcherTimer.reset();
                    launcherPhase = 6;
                }
                break;

            case 6:
                //pasue before third ball
                if (launcherTimer.milliseconds() >= 2000) {
                    intakeOn();
                    launcher.launchIfReady();
                    launcherTimer.reset();
                    launcherPhase = 7;
                }
                break;

            case 7:
                if (launcherTimer.milliseconds() >= 1000) {
                    intakeOff();
                    launcher.stop();
                    launcher.reset();
                    launcherActive = false;
                    launcherPhase = 0;
                    return true;
                }
                break;
        }

        return false;
    }

    // ---------------- LIMELIGHT TARGET LOCK USING PEDRO DRIVE ----------------
    private void startTargetLock() {
        if (limelight == null) {
            // no limelight, treat as instantly done
            aimingActive = false;
            return;
        }

        targetLockPID.reset();
        filteredTx = 0.0;
        lastPid = 0.0;
        aimingActive = true;
        aimTimer.reset();   // start the timeout timer
    }

    /**
     * Non-blocking aim loop using follower.setTeleOpDrive().
     * Returns true when locked, false while still aiming.
     */
    private boolean updateTargetLock() {
        if (!aimingActive || limelight == null) {
            return true;
        }

        // Timeout: if we've aimed for too long, just move on and shoot anyway
        if (aimTimer.milliseconds() > MAX_AIM_TIME_MS) {
            follower.setTeleOpDrive(0, 0, 0, true);
            targetLockPID.reset();
            aimingActive = false;
            panelsTelemetry.debug("Aim", "Timed out, shooting anyway");
            return true;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            // No valid target yet - stop motion but keep trying
            follower.setTeleOpDrive(0, 0, 0, true);
            panelsTelemetry.debug("Aim", "No valid target");
            return false;
        }

        double tx = result.getTx();

        // simple low-pass filter on tx
        filteredTx = (TX_FILTER_ALPHA * tx) + ((1.0 - TX_FILTER_ALPHA) * filteredTx);

        double pid = targetLockPID.update(0, tx);
        lastPid = pid;

        boolean pidSmall = Math.abs(pid) <= PID_TOLERANCE;
        boolean txSmall = Math.abs(filteredTx) <= TX_TOLERANCE;

        panelsTelemetry.debug("Aim tx", tx);
        panelsTelemetry.debug("Aim f_tx", filteredTx);
        panelsTelemetry.debug("Aim pid", pid);

        if (pidSmall && txSmall) {
            // Locked
            follower.setTeleOpDrive(0, 0, 0, true);
            targetLockPID.reset();
            aimingActive = false;
            panelsTelemetry.debug("Aim", "Locked");
            return true;
        } else {
            // rotate to reduce tx (same sign convention as AutoBlue: -pid on rotation)
            follower.setTeleOpDrive(0, 0, -pid, true);
            return false;
        }
    }

    // ---------------- MAIN AUTO STATE MACHINE ----------------
    public int autonomousPathUpdate() {
        /*
         * Sequence:
         *
         * Path1,
         *   aim w/ Limelight, shoot preload,
         * Path2,
         *   intake ON,
         * Path3,
         *   intake OFF,
         * Path4,
         *   aim, shoot,
         * Path5,
         *   intake ON,
         * Path6,
         *   intake OFF,
         * Path7,
         *   aim, shoot,
         * Path8,
         *   intake ON,
         * Path9,
         *   intake OFF,
         * Path10,
         *   aim, shoot,
         * Path11.
         */

        switch (pathState) {

            // --- PATH 1 ---
            case 0:
                follower.followPath(paths.Path1, true);
                pathState = 1;
                break;

            case 1:
                if (!follower.isBusy()) {
                    startTargetLock();
                    pathState = 2;   // aim before first shooting
                }
                break;

            case 2:
                if (updateTargetLock()) {
                    beginLauncherSequence(); // preload shooting sequence
                    pathState = 3;
                }
                break;

            case 3:
                if (updateLauncherSequence()) {
                    follower.followPath(paths.Path2, true);
                    pathState = 4;
                }
                break;

            // --- PATH 2 -> INTAKE ON -> PATH 3 -> INTAKE OFF ---
            case 4:
                if (!follower.isBusy()) {
                    intakeOn();
                    follower.followPath(paths.Path3, true);
                    pathState = 5;
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    intakeOff();
                    follower.followPath(paths.Path4, true);
                    pathState = 6;
                }
                break;

            // --- PATH 4 -> AIM + SHOOT ---
            case 6:
                if (!follower.isBusy()) {
                    startTargetLock();
                    pathState = 7;
                }
                break;

            case 7:
                if (updateTargetLock()) {
                    beginLauncherSequence();
                    pathState = 8;
                }
                break;

            case 8:
                if (updateLauncherSequence()) {
                    follower.followPath(paths.Path5, true);
                    pathState = 9;
                }
                break;

            // --- PATH 5 -> INTAKE ON -> PATH 6 -> INTAKE OFF ---
            case 9:
                if (!follower.isBusy()) {
                    intakeOn();
                    follower.followPath(paths.Path6, true);
                    pathState = 10;
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    intakeOff();
                    follower.followPath(paths.Path7, true);
                    pathState = 11;
                }
                break;

            // --- PATH 7 -> AIM + SHOOT ---
            case 11:
                if (!follower.isBusy()) {
                    startTargetLock();
                    pathState = 12;
                }
                break;

            case 12:
                if (updateTargetLock()) {
                    beginLauncherSequence();
                    pathState = 13;
                }
                break;

            case 13:
                if (updateLauncherSequence()) {
                    intakeOn(); // Path8 is with intake ON
                    follower.followPath(paths.Path8, true);
                    pathState = 14;
                }
                break;

            // --- PATH 8 (INTAKE ON) -> PATH 9 -> INTAKE OFF ---
            case 14:
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path9, true);
                    pathState = 15;
                }
                break;

            case 15:
                if (!follower.isBusy()) {
                    intakeOff();
                    follower.followPath(paths.Path10, true);
                    pathState = 16;
                }
                break;

            // --- PATH 10 -> AIM + SHOOT -> PATH 11 ---
            case 16:
                if (!follower.isBusy()) {
                    startTargetLock();
                    pathState = 17;
                }
                break;

            case 17:
                if (updateTargetLock()) {
                    beginLauncherSequence();
                    pathState = 18;
                }
                break;

            case 18:
                if (updateLauncherSequence()) {
                    follower.followPath(paths.Path11, true);
                    pathState = 19;
                }
                break;

            case 19:
                if (!follower.isBusy()) {
                    pathState = 20;  // done
                }
                break;

            case 20:
            default:
                // idle
                break;
        }

        return pathState;
    }
}



