package org.firstinspires.ftc.teamcode.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Controller headingController;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.312558752345288);
        c.yPodOffset.set(-2.053033423236036);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.33110048121875524);
                Controller secondaryTranslationalForward = Controller.proportional(0.12233278064253127);
                Controller primaryTranslationalLateral = Controller.proportional(0.3457511933940869);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1277458273170771);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018067831013173944));
                c.brake.set(Controller.proportionalFeedforward(0.015357656361197852));

                headingController = Controller.proportional(4.9960927734171845);
                c.headingFeedback.set(headingController);
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.053240586777805576, 0.005042746113972079));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12274958149040967, 0.08326705935517402));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-2.914704975646865E-4, 8.679349584149302E-4));

                c.maxAchievableForwardVelocity.set(61.957288458158544);
                c.maxAchievableStrafeVelocity.set(50.693954613475135);
                c.naturalForwardDeceleration.set(32.8583368535251);
                c.naturalStrafeDeceleration.set(64.30232196075896);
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