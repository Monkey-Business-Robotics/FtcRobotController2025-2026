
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

@Autonomous(name = "RED Shoot First", group = "Autonomous")
public class ShootFirst extends LinearOpMode {

    private Follower follower;
    private Launcher launcher;

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    // ====================================
    // PATH POSITIONS
    // ====================================


    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(56, 36, 270);
    private final Pose point2Start = poseFactory.of(56, 36, 0);
    private final Pose point2 = poseFactory.of(20.6934, 35.1988, 0);
    private final Pose point3Start = poseFactory.of(20.6934, 35.1988, 0);
    private final Pose point3 = poseFactory.of(11.0704, 92.777, 0);



    // ====================================
    // AUTONOMOUS STAGES
    // ====================================

    private enum AutoStage {
        SHOOTING,
        DRIVING,
        COMPLETE
    }

    private AutoStage stage = AutoStage.SHOOTING;

    // ====================================
    // PATH ROUTINE
    // ====================================

    public Command autoRoutine() {

        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower,path3())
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
        follower.update();

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        telemetry.addLine(
                "Ready: Shoot 4 pollen balls, then drive");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            launcher.stopAll();
            return;
        }

        // Start firing while stationary
        stage = AutoStage.SHOOTING;
        launcher.startAutoPollen();

        while (opModeIsActive()) {

            // Keep Pedro Pathing updated
            follower.update();

            switch (stage) {

                case SHOOTING:

                    launcher.updateAuto();

                    if (launcher.isAutoFinished()) {

                        // Start driving only after shooting
                        schedule(autoRoutine());

                        stage = AutoStage.DRIVING;
                    }

                    break;

                case DRIVING:

                    Scheduler.execute();

                    break;

                case COMPLETE:
                    break;
            }

            // ====================================
            // TELEMETRY
            // ====================================

            telemetry.addData("Stage", stage);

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

// ====================================
// PATH 3
// ====================================

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

}

