
package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.ContorlMechamisms.DePollonator;
import org.firstinspires.ftc.teamcode.ContorlMechamisms.Launcher;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Biobuzz TeleOp", group = "TeleOp")
public class BiobuzzTeleOp extends OpMode {

    private Follower follower;
    private Launcher launcher;
    private DePollonator depollenator;

    public static double DRIVE_SPEED = 0.98;

    private boolean lastPollenBurst = false;
    private boolean lastReset = false;
    private boolean pollenEmergencyStop = false;

    // ====================================
    // INITIALIZATION
    // ====================================

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        depollenator = new DePollonator(
                hardwareMap,
                telemetry
        );

        depollenator.dePollenLeft(false);
        depollenator.dePollonRight(false);

        telemetry.addData("Status", "Ready");
        telemetry.update();
    }

    // ====================================
    // MAIN LOOP
    // ====================================

    @Override
    public void loop() {

        // ====================================
        // DRIVE SPEED
        // ====================================

        if (gamepad1.left_trigger > 0.1) {
            DRIVE_SPEED = 0.5;
        } else {
            DRIVE_SPEED = 0.98;
        }

        // ====================================
        // GAMEPAD 1 - ROBOT CENTRIC DRIVE
        // ====================================

        double forward =
                -gamepad1.left_stick_y * DRIVE_SPEED;

        double lateral =
                -gamepad1.left_stick_x * DRIVE_SPEED;

        double heading =
                -gamepad1.right_stick_x * DRIVE_SPEED;

        follower.manual(
                forward,
                lateral,
                heading
        );

        follower.update();

        // ====================================
        // GAMEPAD 2 - POLLEN EMERGENCY STOP
        // ====================================

        // D-pad down disables the pollen shooter.
        if (gamepad2.dpad_down) {

           pollenEmergencyStop = true;

        } else if (gamepad2.dpad_up
                && !lastReset
                && !gamepad2.a) {
            // Release A before clearing the fault.
            launcher.clearPollenFault();

            pollenEmergencyStop = false;
        }

        // ====================================
        // GAMEPAD 2 - SHOOTERS
        // ====================================

        // Hold A for pollen (Bang-Bang).
        // Hold B for nectar (REV PIDF).

        boolean runPollen =
                gamepad2.a && !pollenEmergencyStop;

        boolean runNectar =
                gamepad2.b;

        launcher.update(
                runPollen,
                runNectar
        );

        // ====================================
        // GAMEPAD 2 - POLLEN FIRING
        // ====================================

        boolean singleShot =
                gamepad2.right_trigger > 0.1;

        boolean burstShot =
                gamepad2.right_bumper;

        // Right trigger launches one pollen.
        // Launcher handles button edge detection.
        launcher.runLaunchServo(singleShot);

        // Right bumper launches four pollen.
        if (runPollen
                && burstShot
                && !lastPollenBurst
                && !singleShot) {

            launcher.launchPollen(4);
        }

        // ====================================
        // GAMEPAD 2 - NECTAR GATE
        // ====================================

        // Left trigger opens nectar gate.
        launcher.controlGate(
                gamepad2.left_trigger > 0.1
        );

        // ====================================
        // GAMEPAD 2 - INTAKE
        // ====================================

        // Hold X for forward.
        // Hold Y for reverse.

        launcher.runIntake(
                gamepad2.x,
                gamepad2.y
        );

        // ====================================
        // GAMEPAD 2 - DEPOLLENATORS
        // ====================================

        // Left bumper activates both collectors.

        depollenator.dePollenLeft(
                gamepad2.left_bumper
        );

        depollenator.dePollonRight(
                gamepad2.left_bumper
        );

        // ====================================
        // SAVE BUTTON STATES
        // ====================================

        lastPollenBurst = burstShot;

        lastReset = gamepad2.dpad_up;

        // ====================================
        // TELEMETRY
        // ====================================

        telemetry.addLine("------ DRIVE ------");

        telemetry.addData(
                "Drive Mode",
                "Robot Centric"
        );

        telemetry.addData(
                "Drive Speed",
                DRIVE_SPEED
        );

        telemetry.addLine("------ SHOOTERS ------");

        telemetry.addData(
                "Pollen Enabled",
                runPollen ? "ON" : "OFF"
        );

        telemetry.addData(
                "Pollen Emergency Stop",
                pollenEmergencyStop
        );

        telemetry.addData(
                "Nectar Enabled",
                runNectar ? "ON" : "OFF"
        );

        launcher.telemetry();

        telemetry.update();
    }

    // ====================================
    // STOP
    // ====================================

    @Override
    public void stop() {

        if (follower != null) {
            follower.stop();
        }

        if (launcher != null) {
            launcher.stopAll();
        }

        if (depollenator != null) {

            depollenator.dePollenLeft(false);

            depollenator.dePollonRight(false);
        }
    }
}
