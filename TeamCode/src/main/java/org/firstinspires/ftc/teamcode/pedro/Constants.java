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
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.293172941433164);
        c.yPodOffset.set(-0.3901200782595657);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.26013424365152704);
                Controller secondaryTranslationalForward = Controller.proportional(0.09611265211423203);
                Controller primaryTranslationalLateral = Controller.proportional(0.320876073304719);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11855513511950597);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014942923255376822));
                c.brake.set(Controller.proportionalFeedforward(0.012701484767070299));

                c.headingFeedback.set(Controller.proportional(2.7138123035187487));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04589446944088755, 0.005544783671307709));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07870060841806452, 0.0677229838505917));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016230935850003137, 0.0019021036917431767));

                c.maxAchievableForwardVelocity.set(66.24412033648552);
                c.maxAchievableStrafeVelocity.set(54.11954904145281);
                c.naturalForwardDeceleration.set(29.09382919413998);
                c.naturalStrafeDeceleration.set(58.56739587035447);
            }
    );
 /*   public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.15306113273140015);
        c.yPodOffset.set(-0.7674682046484759);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.21903033235194908);
                Controller secondaryTranslationalForward = Controller.proportional(0.0809258552057759);
                Controller primaryTranslationalLateral = Controller.proportional(0.8742750363557763);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3230212648742411);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014697584108478486));
                c.brake.set(Controller.proportionalFeedforward(0.012492946492206712));

                c.headingFeedback.set(Controller.proportional(2.1908453420051757));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04672412240491579, 0.007142969863896932));

                c.linearBrakeCoefficients.set(Matrix.diag(0.017743582415614197, 0.03805132048704124));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-1.237401942670438E-4, 0.0019663516419557003));

                c.maxAchievableForwardVelocity.set(123.36597004178645);
                c.maxAchievableStrafeVelocity.set(37.17465612784463);
                c.naturalForwardDeceleration.set(39.11260081255094);
                c.naturalStrafeDeceleration.set(78.07225567068566);
            }
    );

  */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}