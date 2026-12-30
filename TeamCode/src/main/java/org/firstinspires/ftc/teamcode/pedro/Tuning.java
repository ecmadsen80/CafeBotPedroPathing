package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

public class Tuning {

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner(hardwareMap -> new Swerve(
                hardwareMap,
                Constants.driveConfig,
                new AS5600CoaxialPod(hardwareMap, Constants.leftPod),
                new AS5600CoaxialPod(hardwareMap, Constants.rightPod)
        ));
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.pinpointConfig),
                hardwareMap -> new Swerve(
                        hardwareMap,
                        Constants.driveConfig,
                        new AS5600CoaxialPod(hardwareMap, Constants.leftPod),
                        new AS5600CoaxialPod(hardwareMap, Constants.rightPod)
                )
        );
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Swerve(
                        hardwareMap,
                        Constants.driveConfig,
                        new AS5600CoaxialPod(hardwareMap, Constants.leftPod),
                        new AS5600CoaxialPod(hardwareMap, Constants.rightPod)
                ),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.pinpointConfig),
                () -> new Foresight(Constants.foresightConfig)
        );
    }
}