
package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.paths.interpolator.Interpolator.linear;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ContorlMechamisms.Launcher;

@Autonomous(name = "Blue Shoot Second", group = "Autonomous")
public class BlueShootSecond extends LinearOpMode {

    private Follower follower;
    private Launcher launcher;

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    // ====================================
    // PATH POSITIONS
    // ====================================


    private final Pose start = poseFactory.of(80.4775, 8.5795, 270);
    private final Pose path1 = poseFactory.of(80.6707, 24.0232, 270);
    private final Pose point2Start = poseFactory.of(80.6707, 24.0232, 270);
    private final Pose point2 = poseFactory.of(127.2017, 17.901, 180);
    // ====================================
    // WAIT SETTINGS
    // ====================================

    private static final double START_DELAY_SECONDS = 7.0;

    private final ElapsedTime waitTimer =
            new ElapsedTime();

    // ====================================
    // AUTONOMOUS STAGES
    // ====================================

    private enum AutoStage {
        WAITING,
        SHOOTING,
        DRIVING
    }

    private AutoStage stage = AutoStage.WAITING;

    // ====================================
    // PATH ROUTINE
    // ====================================

    public Command autoRoutine() {

        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    // ====================================
    // AUTONOMOUS
    // ====================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        telemetry.addLine(
                "Ready: Wait 15 sec, shoot 4, then drive");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            launcher.stopAll();
            return;
        }

        // Begin the 15-second delay
        waitTimer.reset();
        stage = AutoStage.WAITING;

        while (opModeIsActive()) {

            // Keep Pedro Pathing updated
            follower.update();

            switch (stage) {

                // ====================================
                // WAIT 15 SECONDS
                // ====================================

                case WAITING:

                    if (waitTimer.seconds()
                            >= START_DELAY_SECONDS) {

                        // Start firing without moving
                        launcher.startAutoPollen();

                        stage = AutoStage.SHOOTING;
                    }

                    break;

                // ====================================
                // FIRE FOUR BALLS
                // ====================================

                case SHOOTING:

                    launcher.updateAuto();

                    if (launcher.isAutoFinished()) {

                        // Shooting completed or timed out
                        // Start driving along both paths
                        schedule(autoRoutine());

                        stage = AutoStage.DRIVING;
                    }

                    break;

                // ====================================
                // FOLLOW PATHS
                // ====================================

                case DRIVING:

                    Scheduler.execute();

                    break;
            }

            // ====================================
            // TELEMETRY
            // ====================================

            telemetry.addData("Stage", stage);

            if (stage == AutoStage.WAITING) {

                telemetry.addData(
                        "Wait Time Remaining",
                        "%.1f sec",
                        Math.max(
                                0,
                                START_DELAY_SECONDS
                                        - waitTimer.seconds()
                        )
                );
            }

            telemetry.addData(
                    "x", follower.pose().x());

            telemetry.addData(
                    "y", follower.pose().y());

            telemetry.addData(
                    "heading", follower.pose().heading());

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Distance remaining",
                        follower.distanceToEndpoint());

                telemetry.addData(
                        "Path number",
                        follower.pathIndex());
            }

            launcher.telemetry();

            telemetry.update();
        }

        launcher.stopAll();
    }

    // ====================================
    // PATH 1
    // ====================================

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }


    // ====================================
    // PATH 2
    // ====================================

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}

