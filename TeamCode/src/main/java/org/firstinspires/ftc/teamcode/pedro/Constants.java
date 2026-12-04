package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
            new ThreeWheelLocalizer(h, localizerConfig),
            new Mecanum(h, drivetrainConfig),
            null
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FrontLeft");
        c.frontRightName.set("FrontRight");
        c.backLeftName.set("RearLeft");
        c.backRightName.set("RearRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // ------------------------------------------------------------------
    // goBILDA swingarm odometry pods.
    //
    // Encoder scale is physical, so it is already correct:
    //   48 mm wheel  ->  PI * 48 / 25.4 = 5.937 in per revolution
    //   2000 counts per wheel revolution
    //   -> 0.002968 in per count (~337 counts per inch)
    //
    // If your pods have a different wheel or encoder, change the two
    // numbers below and everything else follows.
    // ------------------------------------------------------------------
    public static final double ODOM_WHEEL_DIAMETER_MM = 48.0;
    public static final double ODOM_COUNTS_PER_REV = 2000.0;
    public static final double ODOM_INCHES_PER_TICK =
            Math.PI * (ODOM_WHEEL_DIAMETER_MM / 25.4) / ODOM_COUNTS_PER_REV;

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("leftOdo");
        c.rightEncoderName.set("rightOdo");
        c.strafeEncoderName.set("strafe");

        // TODO measure these three, in inches from the robot center.
        //  leftPodY  = left pod distance to the left  (+)
        //  rightPodY = right pod distance to the right (-)
        //  strafePodX = strafe pod distance forward (+)
        // The Three Wheel Tuner's Left/Right Offset and Turn stages print
        // the exact values; paste its generated block over this one.
        c.leftPodY.set(1.0);
        c.rightPodY.set(-1.0);
        c.strafePodX.set(0.0);

        c.forwardTicksToInches.set(ODOM_INCHES_PER_TICK);
        c.strafeTicksToInches.set(ODOM_INCHES_PER_TICK);
        // For a 3-pod robot this equals forwardTicksToInches once the real
        // leftPodY/rightPodY are filled in above.
        c.turnTicksToRadians.set(ODOM_INCHES_PER_TICK);

        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });
}
