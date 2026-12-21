package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;

@Autonomous(name = "Drive Straight 24 Inches", group = "Autonomous")
public class DriveStraightAuto extends LinearOpMode {
    private Follower follower;

    @Override
    public void runOpMode() {
        // 1. Initialize Follower using Constants
        follower = Constants.create(hardwareMap);

        // 2. Set starting pose (x = 0, y = 0, heading = 0 rad)
        Pose startPose = new Pose(0, 0, 0);
        follower.setPose(startPose);

        // 3. Create a straight line path driving 24 inches forward on X axis
        Path drivePath = Paths.line(Vector2D.cartesian(0, 0), Vector2D.cartesian(24, 0)).constant(0);

        waitForStart();

        // 4. Start following the path
        follower.follow(drivePath);

        // 5. Main loop: update follower until destination is reached
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            // Telemetry reporting current pose
            telemetry.addData("X (in)", follower.pose().x());
            telemetry.addData("Y (in)", follower.pose().y());
            telemetry.addData("Heading (rad)", follower.pose().heading());
            telemetry.update();
        }
    }
}