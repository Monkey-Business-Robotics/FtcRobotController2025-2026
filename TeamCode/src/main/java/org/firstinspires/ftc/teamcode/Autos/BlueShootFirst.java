
package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ContorlMechamisms.Launcher;

@Autonomous(name = "BLUE Shoot First", group = "Autonomous")
public class BlueShootFirst extends LinearOpMode {

    private Follower follower;
    private Launcher launcher;

    private static final int POLLEN_COUNT = 4;

    private boolean shootingSuccessful = false;

    // ====================================
    // AUTONOMOUS STATES
    // ====================================

    private enum AutoStage {
        SHOOTING,
        DRIVING,
        COMPLETE
    }

    private AutoStage autoStage = AutoStage.SHOOTING;

    // ====================================
    // PATH POSES
    // ====================================

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    private final Pose start =
            poseFactory.of(85.7488, 132.2109, 90);

    private final Pose path1 =
            poseFactory.of(86.1352, 109.5993, 180);

    private final Pose point2Start =
            poseFactory.of(86.1352, 109.5993, 180);

    private final Pose point2 =
            poseFactory.of(107.0136, 106.1235, 180);

    private final Pose point3Start =
            poseFactory.of(107.0136, 106.1235, 180);

    private final Pose point3 =
            poseFactory.of(130.7373, 51.5103, 180);

    // ====================================
    // PATH DEFINITIONS
    // ====================================

    public Path path1() {
        return Paths.line(start, path1)
                .linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3)
                .linear(point3Start, point3);
    }

    // ====================================
    // DRIVING ROUTINE
    // ====================================

    private Command autoRoutine() {

        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3())
        );
    }

    // ====================================
    // MAIN AUTONOMOUS PROGRAM
    // ====================================

    @Override
    public void runOpMode() {

        // Reset the command scheduler.

        Scheduler.reset();

        // Initialize Pedro Pathing.

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        follower.update();

        // Initialize the integrated launcher.

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        autoStage = AutoStage.SHOOTING;

        shootingSuccessful = false;

        telemetry.addData(
                "Status",
                "Initialized"
        );

        telemetry.addData(
                "Autonomous",
                "BLUE Shoot First"
        );

        telemetry.addData(
                "Pollen Count",
                POLLEN_COUNT
        );

        telemetry.update();

        // Wait for the autonomous period to start.

        waitForStart();

        if (isStopRequested()) {

            launcher.stopAll();

            follower.stop();

            Scheduler.reset();

            return;
        }

        try {

            // ====================================
            // START POLLEN SHOOTING SEQUENCE
            // ====================================

            // The robot remains stationary.
            // Launcher handles spinup, readiness,
            // gate timing, and all four shots.

            launcher.startAutoPollen(POLLEN_COUNT);

            // ====================================
            // MAIN AUTONOMOUS LOOP
            // ====================================

            while (opModeIsActive()) {

                follower.update();

                switch (autoStage) {

                    // ====================================
                    // STAGE 1 - SHOOT POLLEN
                    // ====================================

                    case SHOOTING:

                        launcher.updateAuto();

                        if (launcher.isAutoFinished()) {

                            shootingSuccessful =
                                    launcher.didAutoSucceed();

                            // Start driving after the
                            // shooting sequence finishes.

                            schedule(autoRoutine());

                            autoStage = AutoStage.DRIVING;
                        }

                        break;

                    // ====================================
                    // STAGE 2 - FOLLOW PATHS
                    // ====================================

                    case DRIVING:

                        Scheduler.execute();

                        break;

                    // ====================================
                    // STAGE 3 - COMPLETE
                    // ====================================

                    case COMPLETE:

                        break;
                }

                // ====================================
                // AUTONOMOUS TELEMETRY
                // ====================================

                telemetry.addLine(
                        "------ AUTONOMOUS ------"
                );

                telemetry.addData(
                        "Auto Stage",
                        autoStage
                );

                telemetry.addData(
                        "Shooting Successful",
                        shootingSuccessful
                );

                telemetry.addData(
                        "Pollen Shots Commanded",
                        launcher.getBallsFired()
                );

                telemetry.addData(
                        "Launcher State",
                        launcher.getAutoState()
                );

                telemetry.addData(
                        "Launcher Timeout",
                        launcher.didAutoTimeout()
                );


                telemetry.addLine(
                        "------ LAUNCHER ------"
                );

                launcher.telemetry();

                telemetry.update();

                idle();
            }

        } finally {

            // ====================================
            // STOP ALL MECHANISMS
            // ====================================

            launcher.stopAll();

            follower.stop();

            Scheduler.reset();
        }
    }
}
