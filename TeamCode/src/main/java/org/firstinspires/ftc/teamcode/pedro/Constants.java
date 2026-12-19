package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        // Instantiate your 2 swerve pods using your custom AS5600 I2C encoder driver
        AS5600CoaxialPod left = new AS5600CoaxialPod(h, leftPod);
        AS5600CoaxialPod right = new AS5600CoaxialPod(h, rightPod);

        // Instantiate the Swerve drivetrain with the 2 pods
        Swerve drivetrain = new Swerve(h, driveConfig, left, right);

        // Instantiate the Pinpoint localizer
        PinpointLocalizer localizer = new PinpointLocalizer(h, pinpointConfig);

        return new Follower(localizer, drivetrain, new Foresight(foresightConfig));
    }

    public static SwerveConfig driveConfig = new SwerveConfig(
            c -> {
                c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
                c.manualBrakeMode.set(true);
                c.voltageCompensation.set(false);
            }
    );

    public static PinpointConfig pinpointConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {});

    // Left Pod Configuration (servoEncoderName refers to your AS5600 device name in Robot Configuration)
    public static CoaxialPodConfig leftPod = new CoaxialPodConfig(
            c -> {
                c.name.set("leftPod");
                c.motorName.set("left_drive");
                c.servoName.set("left_turn");
                c.servoEncoderName.set("as5600Left");
                c.podOffset.set(Vector2D.cartesian(0, 6.0));
                c.turnController.set(Controller.pid(0.3, 0, 0.005)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
            }
    );

    // Right Pod Configuration
    public static CoaxialPodConfig rightPod = new CoaxialPodConfig(
            c -> {
                c.name.set("rightPod");
                c.motorName.set("right_drive");
                c.servoName.set("right_turn");
                c.servoEncoderName.set("as5600Right");
                c.podOffset.set(Vector2D.cartesian(0, -6.0));
                c.turnController.set(Controller.pid(0.3, 0, 0.005)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
            }
    );
}