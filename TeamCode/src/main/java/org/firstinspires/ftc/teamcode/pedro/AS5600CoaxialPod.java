package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.*;

import java.util.HashMap;
import java.util.Map;

/**
 * Custom SwervePod implementation for swerve pods using a steering DcMotorEx
 * and the AS5600 I2C AbsoluteEncoderDriver.
 */
public class AS5600CoaxialPod implements SwervePod {
    private final String name;
    private final AbsoluteEncoderDriver turnEncoder;
    private final DcMotorEx turnMotor;
    private final DcMotorEx driveMotor;

    private final CoaxialPodConfig config;

    private double lastDrivePower = 0;
    private double lastTurnPower = 0;

    public AS5600CoaxialPod(HardwareMap hardwareMap, CoaxialPodConfig config) {
        this.config = config;
        this.name = config.name.get();

        this.driveMotor = hardwareMap.get(DcMotorEx.class, config.motorName.get());
        this.turnMotor = hardwareMap.get(DcMotorEx.class, config.servoName.get());
        this.turnEncoder = hardwareMap.get(AbsoluteEncoderDriver.class, config.servoEncoderName.get());

        setToFloat();

        driveMotor.setDirection(config.driveDirection.get());
        turnMotor.setDirection(config.servoDirection.get());

        // Recommended: set steering motor to BRAKE mode so it holds angle firmly when stopped
        turnMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turnMotor.setPower(0);
    }

    @Override
    public Vector2D getOffset() {
        return config.podOffset.get();
    }

    @Override
    public double getAngle() {
        return getAngleAfterOffsetRad();
    }

    @Override
    public double adjustThetaForEncoder(double wheelTheta) {
        double t = config.encoderReversed.get()
                ? wheelTheta - Math.PI / 2.0
                : Math.PI / 2.0 - wheelTheta;
        return Angle.normalize(t);
    }

    @Override
    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
        // boolean encoderReversed = config.encoderReversed.get();

        double actualRad = getAngleAfterOffsetRad();
        actualRad = Angle.normalize(actualRad);
/*
        double desiredRad = encoderReversed ? targetAngleRad : (2 * Math.PI - targetAngleRad);
        desiredRad += Math.PI / 2.0;
        desiredRad = Angle.normalize(desiredRad);

 */
        double desiredRad = adjustThetaForEncoder(targetAngleRad);

        double mag = Angle.smallestDifference(actualRad, desiredRad);
        double dir = Angle.turnDirection(actualRad, desiredRad);
        double signedRad = (mag == Math.PI) ? -Math.PI : mag * dir;
        double errorRad = signedRad;

        if (Math.abs(errorRad) > (Math.PI / 2.0)) {
            desiredRad = Angle.normalize(desiredRad + Math.PI);
            drivePower = -drivePower;

            mag = Angle.smallestDifference(actualRad, desiredRad);
            dir = Angle.turnDirection(actualRad, desiredRad);
            signedRad = (mag == Math.PI) ? -Math.PI : mag * dir;
            errorRad = signedRad;
        }

        double turnPower;
        if (Math.abs(errorRad) < (2.0 * Math.PI / 180.0)) {
            turnPower = Utils.clamp(config.turnController.get().calculate(0, errorRad), -1.0, 1.0);
        } else {
            turnPower = Utils.clamp(
                    config.turnController.get().calculate(
                            Angle.turnDirection(actualRad, desiredRad), errorRad
                    ),
                    -1.0,
                    1.0
            );
        }

        double servoCachingThreshold = config.servoCachingThreshold.get();
        double motorCachingThreshold = config.motorCachingThreshold.get();

        if (ignoreAngleChanges) {
            lastTurnPower = 0;
            turnMotor.setPower(0);
        } else if (Math.abs(turnPower - lastTurnPower) > servoCachingThreshold || (turnPower == 0 && lastTurnPower != 0)) {
            lastTurnPower = turnPower;
            turnMotor.setPower(turnPower);
        }

        if (Math.abs(drivePower - lastDrivePower) > motorCachingThreshold || (drivePower == 0 && lastDrivePower != 0)) {
            lastDrivePower = drivePower;
            driveMotor.setPower(drivePower);
        }
    }

    @Override
    public void setToFloat() {
        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void setToBreak() {
        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public double getAngleAfterOffsetRad() {
        return getRawAngleRad() - config.angleOffsetRad.get();
    }

    public double getRawAngleRad() {
        turnEncoder.update(); // Polls the AS5600 I2C encoder registers
        double angleDeg = turnEncoder.getAngle(); // Returns 0 to 360 degrees
        return Math.toRadians(angleDeg);
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public Map<String, Object> debug() {
        double rawAngleRad = getRawAngleRad();
        double offsetAngleRad = getAngleAfterOffsetRad();

        Map<String, Object> map = new HashMap<>();
        map.put("turnMotorName", config.servoName.get());
        map.put("rawAngleRad", rawAngleRad);
        map.put("rawAngleDeg", Math.toDegrees(rawAngleRad));
        map.put("angleAfterOffsetRad", offsetAngleRad);
        map.put("angleAfterOffsetDeg", Math.toDegrees(offsetAngleRad));
        map.put("turnMotorPower", turnMotor.getPower());
        map.put("driveMotorPower", driveMotor.getPower());
        return map;
    }
}