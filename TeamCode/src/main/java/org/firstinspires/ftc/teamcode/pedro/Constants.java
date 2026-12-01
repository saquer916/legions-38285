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
        // From the Pinpoint tuner on the bare drivetrain (swing-arm pods as mounted now).
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-0.4094430968517394);
        c.yPodOffset.set(-1.2250866476945053);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // From the Foresight tuner on the bare drivetrain (after the Pinpoint tune). Re-run it once the full robot is built:
    // the extra weight changes the speeds and braking.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.maxAchievableForwardVelocity.set(53.85499685369283);          // in/s
        c.maxAchievableStrafeVelocity.set(43.62908115052516);
        c.naturalForwardDeceleration.set(64.7663464539086);              // in/s^2, coasting at zero power
        c.naturalStrafeDeceleration.set(305.86132342463765);
        c.linearBrakeCoefficients.set(Matrix.diag(0.07593896273666378, 0.2194869534312863));       // braking distance = a v + b v^2
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013679897233138127, -0.0032237430363540073));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03401574022963967, 0.009731765612009585));
        c.forwardTranslational.set(Controller.piecewise(Controller.proportional(0.08345598669348434)).put(2.5, Controller.proportional(0.22587827407882693)));
        c.strafeTranslational.set(Controller.piecewise(Controller.proportional(0.11237465647506174)).put(2.5, Controller.proportional(0.3041482637790172)));
        c.coast.set(Controller.proportionalFeedforward(0.014518024027802475));
        c.brake.set(Controller.proportionalFeedforward(0.012340320423632103));
        c.headingFeedback.set(Controller.proportional(2.4414831907471934));
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
