
package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ContorlMechamisms.Launcher;

@Disabled
@Autonomous(
       name = "Auto Pollen 4 Ball Test",
       group = "Autonomous"
)
public class AutoPollenTest extends OpMode {

    private Follower follower;
    private Launcher launcher;

    private boolean sequenceStarted = false;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        telemetry.addData(
                "Status",
                "Ready to fire 4 pollen balls");

        telemetry.update();
    }

    @Override
    public void start() {

        launcher.startAutoPollen();
        sequenceStarted = true;
    }

    @Override
    public void loop() {

        // Keep Pedro Pathing updated
        follower.update();

        // Non-blocking launcher update
        launcher.updateAuto();

        telemetry.addData(
                "Sequence Started",
                sequenceStarted);

        telemetry.addData(
                "Sequence Running",
                launcher.isAutoRunning());

        telemetry.addData(
                "Sequence Finished",
                launcher.isAutoFinished());

        launcher.telemetry();

        telemetry.update();
    }

    @Override
    public void stop() {

        if (launcher != null) {
            launcher.stopAll();
        }

        if (follower != null) {
            follower.stop();
        }
    }
}
