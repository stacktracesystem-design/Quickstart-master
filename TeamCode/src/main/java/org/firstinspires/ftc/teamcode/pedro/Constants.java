package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftfront");
        c.frontRightName.set("rightfront");
        c.backLeftName.set("leftback");
        c.backRightName.set("rightback");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-1.5039208179383765);   // forward pod is to the RIGHT of centre, so negative
        c.yPodOffset.set(-0.20241286810927503);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.20121609052818665);
                Controller secondaryTranslationalForward = Controller.proportional(0.07434396885720393);
                Controller primaryTranslationalLateral = Controller.proportional(0.2905452158213167);
                Controller secondaryTranslationalLateral = Controller.proportional(0.10734869373482715);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01639196212146079));
                c.brake.set(Controller.proportionalFeedforward(0.013933167803241671));

                c.headingFeedback.set(Controller.proportional(3.0703406253356));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04075752495501687, 0.006971057247210505));

                c.linearBrakeCoefficients.set(Matrix.diag(0.058447879589752214, 0.043252711330998735));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017618147627636073, 0.0022399043170860692));

                c.maxAchievableForwardVelocity.set(62.014944230217125);
                c.maxAchievableStrafeVelocity.set(49.340746532463285);
                c.naturalForwardDeceleration.set(34.476938495929);
                c.naturalStrafeDeceleration.set(53.51570244257016);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
