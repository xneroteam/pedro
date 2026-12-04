package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Measures your three odometry pods and prints a ready-to-paste
 * {@code localizerConfig}.
 *
 * <p>Three steps, all done by hand:
 * <ol>
 *   <li>Push the robot straight forward a known distance.</li>
 *   <li>Push it straight left the same distance.</li>
 *   <li>Rotate it 360 degrees counter-clockwise about its centre.</li>
 * </ol>
 *
 * <p>Each step has an "arm" press and a "record" press, so you can reposition
 * the robot between steps without polluting the tick counts.
 *
 * <p>The Control Hub IMU measures the real rotation angle, so you do not have
 * to hit exactly 360 degrees — any turn of 300 degrees or more works. The
 * angle is integrated from the relative IMU quaternion, so a wrong guess about
 * how the hub is mounted cannot break it. If no IMU is found (or it does not
 * track the turn), it falls back to assuming an exact 360-degree rotation.
 *
 * <p>Press Y on the results screen to page through the block to paste into
 * {@code pedro/Constants.java}. The block is also printed to logcat.
 */
@TeleOp(name = "Odometry Calibration", group = "Setup")
public class OdometryCalibration extends LinearOpMode {

    private static final double MIN_PUSH_IN = 12.0;
    private static final double MAX_PUSH_IN = 72.0;
    private static final double STEP_PUSH_IN = 12.0;

    private DcMotorEx leftPod;
    private DcMotorEx rightPod;
    private DcMotorEx strafePod;

    private double motorSignLeft = 1.0;
    private double motorSignRight = 1.0;
    private double motorSignStrafe = 1.0;

    private IMU imu;
    private boolean imuReady;

    // Rotation is integrated from the IMU quaternion instead of raw yaw, so a
    // wrong hub-mounting guess cannot break the measurement: a constant
    // mounting rotation cancels out of the relative quaternion.
    private Quaternion lastQuat;
    private double rotationAccumDeg;

    // ------------------------------------------------------------------
    // Measurements
    // ------------------------------------------------------------------
    private double pushIn = 24.0;

    private double dirLeft = 1.0;
    private double dirRight = 1.0;
    private double dirStrafe = 1.0;

    private double forwardInPerTick;
    private double strafeInPerTick;

    private double rotationDeg;

    private double leftPodY;
    private double rightPodY;
    private double strafePodX;
    private double turnTicksToRadians;

    private boolean lastDpadLeft;
    private boolean lastDpadRight;

    @Override
    public void runOpMode() {
        ThreeWheelConfig config = Constants.localizerConfig;

        leftPod = hardwareMap.get(DcMotorEx.class, config.leftEncoderName.get());
        rightPod = hardwareMap.get(DcMotorEx.class, config.rightEncoderName.get());
        strafePod = hardwareMap.get(DcMotorEx.class, config.strafeEncoderName.get());

        for (DcMotorEx pod : new DcMotorEx[]{leftPod, rightPod, strafePod}) {
            pod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            pod.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Same factor Pedro's Encoder class applies, so the printed directions
        // behave identically in ThreeWheelLocalizer and ThreeWheelOdometry.
        motorSignLeft = motorSign(leftPod);
        motorSignRight = motorSign(rightPod);
        motorSignStrafe = motorSign(strafePod);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        initImu();

        telemetry.addLine("=== ODOMETRY CALIBRATION ===");
        telemetry.addLine("Step 1: push forward " + (int) pushIn + " in");
        telemetry.addLine("Step 2: push left " + (int) pushIn + " in");
        telemetry.addLine("Step 3: rotate 360 deg CCW about the centre");
        telemetry.addLine();
        telemetry.addLine(imuReady
                ? "IMU found - it will measure the real rotation angle."
                : "No IMU on \"imu\" - you must hit exactly 360 deg.");
        telemetry.addLine("Field tiles are 24 in. D-pad changes the distance.");
        telemetry.addLine("Each step: press A in position, then A after moving.");
        telemetry.addLine("B cancels.");
        telemetry.addLine();
        telemetry.addLine("Press START to begin.");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        if (!stepForwardPush() || !stepStrafePush() || !stepRotation()) {
            finishCancelled();
            return;
        }

        showResults();
    }

    // ------------------------------------------------------------------
    // Step 1: forward scale and left/right directions
    // ------------------------------------------------------------------
    private boolean stepForwardPush() {
        if (!waitForA("STEP 1/3  -  FORWARD", () -> {
            handlePushDistanceDpad();
            telemetry.addLine("Line the robot up against a tile line.");
            telemetry.addLine("Push distance: " + fmt(pushIn) + " in (d-pad changes it).");
            telemetry.addLine();
            telemetry.addLine("Press A while the robot is standing still.");
            telemetry.addLine("Then push it forward and press A again.");
        }, () -> true)) {
            return false;
        }

        final long l0 = leftPod.getCurrentPosition();
        final long r0 = rightPod.getCurrentPosition();
        final long s0 = strafePod.getCurrentPosition();

        boolean ok = waitForA("STEP 1/3  -  PUSH FORWARD", () -> {
            handlePushDistanceDpad();
            telemetry.addLine("Push STRAIGHT FORWARD " + fmt(pushIn) + " in.");
            telemetry.addLine("Do not let it turn. Stop exactly at the line.");
            telemetry.addData("left ticks", leftPod.getCurrentPosition() - l0);
            telemetry.addData("right ticks", rightPod.getCurrentPosition() - r0);
            telemetry.addData("strafe ticks", strafePod.getCurrentPosition() - s0);
        }, () -> Math.abs(leftPod.getCurrentPosition() - l0) > 50
                && Math.abs(rightPod.getCurrentPosition() - r0) > 50);

        if (!ok) {
            return false;
        }

        double dLeft = (leftPod.getCurrentPosition() - l0) * motorSignLeft;
        double dRight = (rightPod.getCurrentPosition() - r0) * motorSignRight;

        dirLeft = dLeft >= 0 ? 1.0 : -1.0;
        dirRight = dRight >= 0 ? 1.0 : -1.0;

        double leftTicksPerInch = Math.abs(dLeft) / pushIn;
        double rightTicksPerInch = Math.abs(dRight) / pushIn;

        if (leftTicksPerInch < 50.0 || leftTicksPerInch > 3000.0
                || rightTicksPerInch < 50.0 || rightTicksPerInch > 3000.0) {
            fail("Forward push looks wrong: "
                            + fmt(leftTicksPerInch) + " / " + fmt(rightTicksPerInch)
                            + " ticks per inch.",
                    "Push the full distance without letting the robot turn.");
            return false;
        }

        // Harmonic mean, exactly like the Pedro tuner.
        double forwardTicksPerInch = 2.0 / (1.0 / leftTicksPerInch + 1.0 / rightTicksPerInch);
        forwardInPerTick = 1.0 / forwardTicksPerInch;

        return true;
    }

    // ------------------------------------------------------------------
    // Step 2: strafe scale and strafe direction
    // ------------------------------------------------------------------
    private boolean stepStrafePush() {
        if (!waitForA("STEP 2/3  -  STRAFE", () -> {
            handlePushDistanceDpad();
            telemetry.addLine("Move the robot to a tile line and line it up sideways.");
            telemetry.addLine("Push distance: " + fmt(pushIn) + " in (d-pad changes it).");
            telemetry.addLine();
            telemetry.addLine("Press A while the robot is standing still.");
            telemetry.addLine("Then push it left and press A again.");
        }, () -> true)) {
            return false;
        }

        final long s0 = strafePod.getCurrentPosition();
        final long l0 = leftPod.getCurrentPosition();
        final long r0 = rightPod.getCurrentPosition();

        boolean ok = waitForA("STEP 2/3  -  PUSH LEFT", () -> {
            handlePushDistanceDpad();
            telemetry.addLine("Push STRAIGHT LEFT " + fmt(pushIn) + " in.");
            telemetry.addLine("Do not let it turn. Stop exactly at the line.");
            telemetry.addData("strafe ticks", strafePod.getCurrentPosition() - s0);
            telemetry.addData("left ticks", leftPod.getCurrentPosition() - l0);
            telemetry.addData("right ticks", rightPod.getCurrentPosition() - r0);
        }, () -> Math.abs(strafePod.getCurrentPosition() - s0) > 50);

        if (!ok) {
            return false;
        }

        double dStrafe = (strafePod.getCurrentPosition() - s0) * motorSignStrafe;
        dirStrafe = dStrafe >= 0 ? 1.0 : -1.0;

        double strafeTicksPerInch = Math.abs(dStrafe) / pushIn;
        if (strafeTicksPerInch < 50.0 || strafeTicksPerInch > 3000.0) {
            fail("Strafe push looks wrong: " + fmt(strafeTicksPerInch)
                            + " ticks per inch.",
                    "Push the full distance and keep the centre pod on the floor.");
            return false;
        }
        strafeInPerTick = 1.0 / strafeTicksPerInch;

        return true;
    }

    // ------------------------------------------------------------------
    // Step 3: pod offsets and turn scale from a full rotation
    // ------------------------------------------------------------------
    private boolean stepRotation() {
        if (!waitForA("STEP 3/3  -  ROTATE", () -> {
            telemetry.addLine("Mark the robot centre on the floor.");
            telemetry.addLine("The centre must stay on that mark while it turns.");
            telemetry.addLine();
            telemetry.addLine("Press A while the robot is standing still.");
            telemetry.addLine("Then rotate 360 deg CCW and press A again.");
        }, () -> true)) {
            return false;
        }

        final long l0 = leftPod.getCurrentPosition();
        final long r0 = rightPod.getCurrentPosition();
        final long s0 = strafePod.getCurrentPosition();

        final boolean[] useImu = {imuReady};
        final double[] podDiff = {0.0};
        resetRotationTracker();

        boolean ok = waitForA("STEP 3/3  -  ROTATE 360 CCW", () -> {
            podDiff[0] = Math.abs((rightPod.getCurrentPosition() - r0)
                    - (leftPod.getCurrentPosition() - l0));

            if (useImu[0]) {
                sampleRotation();
                // Pods say it is turning but the IMU says it is not: the IMU
                // is not tracking this robot, so fall back to an exact 360.
                if (podDiff[0] > 6000.0 && rotationAccumDeg < 45.0) {
                    useImu[0] = false;
                }
            }

            if (useImu[0]) {
                telemetry.addData("IMU rotation", "%.1f deg", rotationAccumDeg);
            } else {
                telemetry.addLine("No usable IMU: turn exactly 360 degrees.");
            }
            telemetry.addData("left ticks", leftPod.getCurrentPosition() - l0);
            telemetry.addData("right ticks", rightPod.getCurrentPosition() - r0);
            telemetry.addData("strafe ticks", strafePod.getCurrentPosition() - s0);
        }, () -> useImu[0] ? rotationAccumDeg >= 300.0 : podDiff[0] > 2000.0);

        if (!ok) {
            return false;
        }

        double dLeft = (leftPod.getCurrentPosition() - l0) * motorSignLeft * dirLeft;
        double dRight = (rightPod.getCurrentPosition() - r0) * motorSignRight * dirRight;
        double dStrafe = (strafePod.getCurrentPosition() - s0) * motorSignStrafe * dirStrafe;

        if (Math.abs(dRight - dLeft) < 100.0) {
            fail("Rotation measured almost nothing on the side pods.",
                    "Check that the side pods roll during a turn.");
            return false;
        }

        rotationDeg = useImu[0] ? rotationAccumDeg : 360.0;
        double rotationRad = Math.toRadians(rotationDeg);

        // CCW is positive: the right pod moves forward and the left pod backward.
        double signedRad = (dRight - dLeft) >= 0 ? rotationRad : -rotationRad;

        leftPodY = -forwardInPerTick * dLeft / signedRad;
        rightPodY = -forwardInPerTick * dRight / signedRad;

        double headingMeasured = forwardInPerTick * (dRight - dLeft) / (leftPodY - rightPodY);
        turnTicksToRadians = forwardInPerTick * rotationRad / Math.abs(headingMeasured);

        // Same correction the Pedro tuner applies to strafePodX.
        strafePodX = turnTicksToRadians * dStrafe / signedRad;

        return true;
    }

    // ------------------------------------------------------------------
    // Results
    // ------------------------------------------------------------------
    private void showResults() {
        List<String> block = buildBlock();

        System.out.println("================ ODOMETRY CALIBRATION ================");
        for (String line : block) {
            System.out.println(line);
        }
        System.out.println("======================================================");

        int page = 0;
        boolean lastY = false;
        while (opModeIsActive()) {
            boolean y = gamepad1.y;
            if (y && !lastY) {
                page = (page + 1) % 3;
            }
            lastY = y;

            telemetry.clearAll();
            if (page == 0) {
                drawSummary();
            } else {
                drawBlockPage(block, page);
            }
            telemetry.addLine();
            telemetry.addLine("Y: next page");
            telemetry.update();
            idle();
        }
    }

    private void drawSummary() {
        telemetry.addLine("=== CALIBRATION DONE ===");
        telemetry.addData("forward in/tick", "%.6f", forwardInPerTick);
        telemetry.addData("strafe in/tick", "%.6f", strafeInPerTick);
        telemetry.addData("turn scale", "%.6f", turnTicksToRadians);
        telemetry.addData("leftPodY", "%.3f in", leftPodY);
        telemetry.addData("rightPodY", "%.3f in", rightPodY);
        telemetry.addData("strafePodX", "%.3f in", strafePodX);
        telemetry.addData("directions", "%s / %s / %s",
                shortDir(dirLeft), shortDir(dirRight), shortDir(dirStrafe));
        telemetry.addData("rotation used", "%.1f deg", rotationDeg);
        telemetry.addLine();

        if (leftPodY - rightPodY < 2.0) {
            telemetry.addLine("WARNING: side pods look too close together.");
            telemetry.addLine("Check the pod wiring and repeat the rotation.");
        }
        if (Math.abs(leftPodY) > 30.0 || Math.abs(rightPodY) > 30.0) {
            telemetry.addLine("WARNING: pod offsets look too large (over 30 in).");
        }
        telemetry.addLine("Press Y for the block to paste into");
        telemetry.addLine("pedro/Constants.java.");
    }

    private void drawBlockPage(List<String> block, int page) {
        int perPage = 7;
        int start = (page - 1) * perPage;
        int end = Math.min(block.size(), start + perPage);

        telemetry.addLine("=== PASTE INTO pedro/Constants.java ===  "
                + page + "/2");
        for (int i = start; i < end; i++) {
            telemetry.addLine(block.get(i));
        }
    }

    private List<String> buildBlock() {
        ThreeWheelConfig config = Constants.localizerConfig;

        List<String> lines = new ArrayList<>();
        lines.add("public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {");
        lines.add("    c.leftEncoderName.set(\"" + config.leftEncoderName.get() + "\");");
        lines.add("    c.rightEncoderName.set(\"" + config.rightEncoderName.get() + "\");");
        lines.add("    c.strafeEncoderName.set(\"" + config.strafeEncoderName.get() + "\");");
        lines.add("    c.leftPodY.set(" + num(leftPodY, 4) + ");");
        lines.add("    c.rightPodY.set(" + num(rightPodY, 4) + ");");
        lines.add("    c.strafePodX.set(" + num(strafePodX, 4) + ");");
        lines.add("    c.forwardTicksToInches.set(" + num(forwardInPerTick, 6) + ");");
        lines.add("    c.strafeTicksToInches.set(" + num(strafeInPerTick, 6) + ");");
        lines.add("    c.turnTicksToRadians.set(" + num(turnTicksToRadians, 6) + ");");
        lines.add("    c.leftEncoderDirection.set(" + dirConstant(dirLeft) + ");");
        lines.add("    c.rightEncoderDirection.set(" + dirConstant(dirRight) + ");");
        lines.add("    c.strafeEncoderDirection.set(" + dirConstant(dirStrafe) + ");");
        lines.add("});");
        return lines;
    }

    private void finishCancelled() {
        telemetry.clearAll();
        telemetry.addLine("Calibration cancelled.");
        telemetry.addLine("Press INIT and START to try again.");
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }

    private void fail(String line1, String line2) {
        telemetry.clearAll();
        telemetry.addLine(line1);
        telemetry.addLine(line2);
        telemetry.update();
        sleep(4000);
    }

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------
    private void initImu() {
        try {
            imu = hardwareMap.tryGet(IMU.class, "imu");
            if (imu == null) {
                List<IMU> all = hardwareMap.getAll(IMU.class);
                if (!all.isEmpty()) {
                    imu = all.get(0);
                }
            }
            if (imu == null) {
                imuReady = false;
                return;
            }
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            imuReady = true;
        } catch (Exception e) {
            imu = null;
            imuReady = false;
        }
    }

    private void resetRotationTracker() {
        rotationAccumDeg = 0.0;
        lastQuat = imuReady ? imu.getRobotOrientationAsQuaternion() : null;
    }

    /**
     * Adds the angle between the last two orientations to the running total.
     *
     * <p>Using the relative quaternion instead of raw yaw means a wrong guess
     * about how the hub is mounted cannot invalidate the measurement: a
     * constant mounting rotation cancels in {@code q1^-1 * q2}.
     */
    private void sampleRotation() {
        if (!imuReady) {
            return;
        }
        Quaternion q = imu.getRobotOrientationAsQuaternion();
        if (lastQuat != null) {
            double dot = q.w * lastQuat.w + q.x * lastQuat.x
                    + q.y * lastQuat.y + q.z * lastQuat.z;
            dot = Math.min(1.0, Math.abs(dot));
            double deltaDeg = Math.toDegrees(2.0 * Math.acos(dot));
            // Deadband removes sensor noise while the robot is standing still.
            if (deltaDeg > 0.02) {
                rotationAccumDeg += deltaDeg;
            }
        }
        lastQuat = q;
    }

    /**
     * Shows a prompt until A is pressed. {@code ready} decides whether the
     * press counts, which stops a step from being recorded before anything
     * has moved. A must be released first, so a held button cannot skip a step.
     */
    private boolean waitForA(String title, Runnable draw, BooleanSupplier ready) {
        while (opModeIsActive() && gamepad1.a) {
            idle();
        }

        while (opModeIsActive()) {
            if (gamepad1.b) {
                return false;
            }

            telemetry.clearAll();
            telemetry.addLine(title);
            telemetry.addLine();
            draw.run();
            telemetry.addLine();
            boolean can = ready.getAsBoolean();
            telemetry.addLine(can
                    ? ">> READY - press A <<"
                    : ">> keep moving, A is ignored <<");
            telemetry.update();

            if (gamepad1.a && can) {
                break;
            }
            idle();
        }

        while (opModeIsActive() && gamepad1.a) {
            idle();
        }
        return opModeIsActive();
    }

    private void handlePushDistanceDpad() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;

        if (left && !lastDpadLeft) {
            pushIn = Math.max(MIN_PUSH_IN, pushIn - STEP_PUSH_IN);
        }
        if (right && !lastDpadRight) {
            pushIn = Math.min(MAX_PUSH_IN, pushIn + STEP_PUSH_IN);
        }

        lastDpadLeft = left;
        lastDpadRight = right;
    }

    private static double motorSign(DcMotorEx motor) {
        return motor.getDirection() == DcMotorSimple.Direction.FORWARD ? 1.0 : -1.0;
    }

    private static String num(double value, int decimals) {
        return String.format(Locale.US, "%." + decimals + "f", value);
    }

    private static String fmt(double value) {
        if (Math.abs(value - Math.rint(value)) < 1.0e-6) {
            return String.valueOf((long) Math.rint(value));
        }
        return num(value, 1);
    }

    private static String dirConstant(double dir) {
        return dir >= 0 ? "Encoder.FORWARD" : "Encoder.REVERSE";
    }

    private static String shortDir(double dir) {
        return dir >= 0 ? "FWD" : "REV";
    }
}
