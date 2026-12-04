package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Self-contained 3-pod odometry tracker.
 *
 * <p>Every hardware name, direction, pod offset and encoder scale is read from
 * {@link Constants#localizerConfig}. That way the values produced by the Pedro
 * Three Wheel Tuner are the only values you ever have to change.
 *
 * <p>Pod layout (measure from the robot center, inches, +x forward / +y left):
 * <pre>
 *   left pod   = (0, leftPodY)      parallel to forward
 *   right pod  = (0, rightPodY)     parallel to forward
 *   strafe pod = (strafePodX, 0)    perpendicular to forward
 * </pre>
 *
 * <p>The integration below matches Pedro's ThreeWheelLocalizer math, so this
 * pose and the tuner's pose agree tick for tick.
 */
public class ThreeWheelOdometry {
    private final DcMotorEx leftPod;
    private final DcMotorEx rightPod;
    private final DcMotorEx strafePod;

    private final double leftSign;
    private final double rightSign;
    private final double strafeSign;

    private final double leftPodY;
    private final double rightPodY;
    private final double strafePodX;

    private final double forwardTicksToInches;
    private final double strafeTicksToInches;
    private final double turnTicksToRadians;

    private double lastLeft;
    private double lastRight;
    private double lastStrafe;

    private double x;
    private double y;
    private double heading;

    public ThreeWheelOdometry(HardwareMap hardwareMap) {
        ThreeWheelConfig config = Constants.localizerConfig;

        leftPod = hardwareMap.get(DcMotorEx.class, config.leftEncoderName.get());
        rightPod = hardwareMap.get(DcMotorEx.class, config.rightEncoderName.get());
        strafePod = hardwareMap.get(DcMotorEx.class, config.strafeEncoderName.get());

        // Odometry pods are unpowered; we only read their encoders.
        for (DcMotorEx pod : new DcMotorEx[]{leftPod, rightPod, strafePod}) {
            pod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            pod.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Pedro also multiplies by the motor's configured direction.
        leftSign = config.leftEncoderDirection.get() * motorSign(leftPod);
        rightSign = config.rightEncoderDirection.get() * motorSign(rightPod);
        strafeSign = config.strafeEncoderDirection.get() * motorSign(strafePod);

        leftPodY = config.leftPodY.get();
        rightPodY = config.rightPodY.get();
        strafePodX = config.strafePodX.get();

        forwardTicksToInches = config.forwardTicksToInches.get();
        strafeTicksToInches = config.strafeTicksToInches.get();
        turnTicksToRadians = config.turnTicksToRadians.get();

        if (Math.abs(leftPodY - rightPodY) < 1.0e-6) {
            throw new IllegalStateException(
                    "leftPodY and rightPodY are identical. "
                            + "Run the Three Wheel Tuner offset stages and paste its localizerConfig.");
        }

        setPose(0.0, 0.0, 0.0);
    }

    private static double motorSign(DcMotorEx motor) {
        return motor.getDirection() == DcMotorSimple.Direction.FORWARD ? 1.0 : -1.0;
    }

    /**
     * Sets the current field pose. Call this after placing the robot at a known spot.
     *
     * @param xInches         field x, inches
     * @param yInches         field y, inches
     * @param headingRadians  heading, radians, CCW positive
     */
    public void setPose(double xInches, double yInches, double headingRadians) {
        x = xInches;
        y = yInches;
        heading = wrapAngle(headingRadians);

        lastLeft = readLeft();
        lastRight = readRight();
        lastStrafe = readStrafe();
    }

    public void reset() {
        setPose(0.0, 0.0, 0.0);
    }

    /** Reads the pods and integrates one pose step. Call once per control loop. */
    public void update() {
        double tickLeft = readLeft();
        double tickRight = readRight();
        double tickStrafe = readStrafe();

        double dTickLeft = tickLeft - lastLeft;
        double dTickRight = tickRight - lastRight;
        double dTickStrafe = tickStrafe - lastStrafe;

        lastLeft = tickLeft;
        lastRight = tickRight;
        lastStrafe = tickStrafe;

        double podYDiff = leftPodY - rightPodY;

        // Robot-frame deltas in inches / radians.
        double deltaX = forwardTicksToInches * (dTickRight * leftPodY - dTickLeft * rightPodY) / podYDiff;
        double deltaY = strafeTicksToInches * dTickStrafe
                - strafeTicksToInches * strafePodX * ((dTickRight - dTickLeft) / podYDiff);
        double deltaRadians = turnTicksToRadians * (dTickRight - dTickLeft) / podYDiff;

        // Exact SE(2) integration, same as Pedro's localizer.
        double rotatedX;
        double rotatedY;
        if (Math.abs(deltaRadians) < 0.001) {
            double term = 1.0 - (deltaRadians * deltaRadians) / 6.0;
            double half = deltaRadians / 2.0;
            rotatedX = term * deltaX - half * deltaY;
            rotatedY = half * deltaX + term * deltaY;
        } else {
            double sinD = Math.sin(deltaRadians);
            double cosD = Math.cos(deltaRadians);
            rotatedX = (sinD / deltaRadians) * deltaX + ((cosD - 1.0) / deltaRadians) * deltaY;
            rotatedY = ((1.0 - cosD) / deltaRadians) * deltaX + (sinD / deltaRadians) * deltaY;
        }

        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);

        x += rotatedX * cosH - rotatedY * sinH;
        y += rotatedX * sinH + rotatedY * cosH;
        heading = wrapAngle(heading + deltaRadians);
    }

    public Pose2D getPose() {
        return new Pose2D(x, y, heading);
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeading() {
        return heading;
    }

    /** Signed tick counts in config units, for diagnostics. */
    public double[] getSignedTicks() {
        return new double[]{readLeft(), readRight(), readStrafe()};
    }

    private double readLeft() {
        return leftPod.getCurrentPosition() * leftSign;
    }

    private double readRight() {
        return rightPod.getCurrentPosition() * rightSign;
    }

    private double readStrafe() {
        return strafePod.getCurrentPosition() * strafeSign;
    }

    public static double wrapAngle(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }
        return angle;
    }
}
