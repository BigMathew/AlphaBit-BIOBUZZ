package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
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

    // Names from the saved DecodeRobotV2 configuration. Verify motor directions
    // with Mecanum Tuner before driving; these are initial directions only.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FrontLeft");
        c.frontRightName.set("FrontRight");
        c.backLeftName.set("BackLeft");
        c.backRightName.set("BackRight");

        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

        c.manualBrakeMode.set(true);
    });

    // Replace this block with Pinpoint Tuner output. Zero offsets and FORWARD
    // directions are setup values, not measurements of this robot.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.9843);
        c.yPodOffset.set(-7.0866);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Replace null with the measured ForesightConfig from Foresight Tuner.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.26802795396840495);
                Controller secondaryTranslationalForward = Controller.proportional(0.0990291671524941);
                Controller primaryTranslationalLateral = Controller.proportional(0.36671773425680865);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13549240392956294);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01166931896273135));
                c.brake.set(Controller.proportionalFeedforward(0.009918921118321647));

                c.headingFeedback.set(Controller.proportional(4.245104174383721));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06426565082801107, 0.003964764979499009));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0763415917346113, 0.07811998893040539));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019757133105562977, 0.0017222922218813241));

                c.maxAchievableForwardVelocity.set(85.15608405286102);
                c.maxAchievableStrafeVelocity.set(70.03850528394545);
                c.naturalForwardDeceleration.set(34.357642312870844);
                c.naturalStrafeDeceleration.set(67.10372023719687);
            }
    );

    public static PinpointLocalizer createLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}
