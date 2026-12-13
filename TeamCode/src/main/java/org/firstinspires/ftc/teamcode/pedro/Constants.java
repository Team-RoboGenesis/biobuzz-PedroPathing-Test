package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("rightBack");
        c.frontRightName.set("leftBack");
        c.backLeftName.set("rightFront");
        c.backRightName.set("leftFront");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("rightBack");
        c.rightEncoderName.set("leftFront");
        c.strafeEncoderName.set("leftBack");
        c.leftPodY.set(4.8010774287194735);
        c.rightPodY.set(-4.607467227826992);
        c.strafePodX.set(1.9461584003066794);
        c.forwardTicksToInches.set(7.155816291574575E-4);
        c.strafeTicksToInches.set(7.396563679790431E-4);
        c.turnTicksToRadians.set(7.035e-4);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.FORWARD);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.8957994375285809);
                Controller secondaryTranslationalForward = Controller.proportional(0.33097395596500057);
                Controller primaryTranslationalLateral = Controller.proportional(1.9101577741520843);
                Controller secondaryTranslationalLateral = Controller.proportional(0.7057522571934461);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015047474610887972));
                c.brake.set(Controller.proportionalFeedforward(0.012790353419254776));

                c.headingFeedback.set(Controller.proportional(1.9814005452006576));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0513262360680731, 0.00681479742043904));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06707981420697139, 0.14603947676111964));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001962827891249885, 0.0));

                c.maxAchievableForwardVelocity.set(69.49263261868339);
                c.maxAchievableStrafeVelocity.set(51.0609654546171);
                c.naturalForwardDeceleration.set(43.24906257468858);
                c.naturalStrafeDeceleration.set(81.19117614105552);
            }
    );
}