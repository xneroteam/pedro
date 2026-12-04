package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Live odometry check. Use this to find out why a tuning stage is failing.
 *
 * <p>Push the robot by hand and watch the numbers:
 * <ul>
 *   <li>Push straight forward: left and right should change together.</li>
 *   <li>Push straight left: the strafe line alone should change.</li>
 *   <li>Turn the robot: left and right must move in opposite directions.</li>
 * </ul>
 *
 * <p>Press A to zero the pose.
 */
@TeleOp(name = "Odometry Pod Diagnostic", group = "Odometry")
public class OdometryPodDiagnostic extends LinearOpMode {

    @Override
    public void runOpMode() {
        ThreeWheelOdometry odometry = new ThreeWheelOdometry(hardwareMap);

        double[] lastTicks = odometry.getSignedTicks();

        telemetry.addLine("Odometry Pod Diagnostic");
        telemetry.addLine("Push the robot by hand.");
        telemetry.addLine("Forward -> left + right both change.");
        telemetry.addLine("Left    -> strafe alone changes.");
        telemetry.addLine("Turn    -> left and right move opposite.");
        telemetry.addLine("Press A to zero the pose.");
        telemetry.update();

        waitForStart();

        boolean lastA = false;

        while (opModeIsActive()) {
            odometry.update();
            Pose2D pose = odometry.getPose();
            double[] ticks = odometry.getSignedTicks();

            double dLeft = ticks[0] - lastTicks[0];
            double dRight = ticks[1] - lastTicks[1];
            double dStrafe = ticks[2] - lastTicks[2];
            lastTicks = ticks;

            if (gamepad1.a && !lastA) {
                odometry.setPose(0.0, 0.0, 0.0);
            }
            lastA = gamepad1.a;

            telemetry.addLine("=== Signed ticks (after direction setting) ===");
            telemetry.addData("left", "%9.0f   d %+.0f", ticks[0], dLeft);
            telemetry.addData("right", "%9.0f   d %+.0f", ticks[1], dRight);
            telemetry.addData("strafe", "%9.0f   d %+.0f", ticks[2], dStrafe);

            telemetry.addLine("=== Pose (inches / degrees) ===");
            telemetry.addData("x", "%.2f in", pose.x);
            telemetry.addData("y", "%.2f in", pose.y);
            telemetry.addData("heading", "%.1f deg", Math.toDegrees(pose.heading));

            telemetry.addLine("=== Config ===");
            telemetry.addData("names",
                    "%s / %s / %s",
                    Constants.localizerConfig.leftEncoderName.get(),
                    Constants.localizerConfig.rightEncoderName.get(),
                    Constants.localizerConfig.strafeEncoderName.get());
            telemetry.addData("pod Y",
                    "left %.3f  right %.3f  strafeX %.3f",
                    Constants.localizerConfig.leftPodY.get(),
                    Constants.localizerConfig.rightPodY.get(),
                    Constants.localizerConfig.strafePodX.get());
            telemetry.addData("in/tick",
                    "fwd %.6f  strafe %.6f  turn %.6f",
                    Constants.localizerConfig.forwardTicksToInches.get(),
                    Constants.localizerConfig.strafeTicksToInches.get(),
                    Constants.localizerConfig.turnTicksToRadians.get());

            // 1 in/tick = 1 count per inch; a real pod is several hundred.
            telemetry.addData("sanity", "push 1 in -> expect ~337 ticks");

            telemetry.update();
            idle();
        }
    }
}
