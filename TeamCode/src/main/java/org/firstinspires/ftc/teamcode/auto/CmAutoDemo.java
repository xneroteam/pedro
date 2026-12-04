package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Example autonomous built only from cm/degree commands.
 *
 * <p>Edit {@link #START_X_CM}, {@link #START_Y_CM}, {@link #START_HEADING_DEG}
 * and the sequence in {@link #runSequence(AutoDrive)}.
 */
@Autonomous(name = "CM Auto Demo", group = "Auto")
public class CmAutoDemo extends LinearOpMode {

    // ------------------------------------------------------------------
    // Where the robot is placed on the field when you press START.
    // Field frame: +x away from the driver, +y to the left, 0 deg = +x.
    // ------------------------------------------------------------------
    private static final double START_X_CM = 0.0;
    private static final double START_Y_CM = 0.0;
    private static final double START_HEADING_DEG = 0.0;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        ThreeWheelOdometry odometry = new ThreeWheelOdometry(hardwareMap);
        AutoDrive auto = new AutoDrive(this, drive, odometry);

        odometry.setPose(
                START_X_CM / AutoConfig.CM_PER_INCH,
                START_Y_CM / AutoConfig.CM_PER_INCH,
                Math.toRadians(START_HEADING_DEG)
        );

        telemetry.addLine("CM Auto Demo");
        telemetry.addData("start pose", odometry.getPose().toString());
        telemetry.addLine("Place the robot, then press START.");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        Pose2D start = odometry.getPose();
        boolean ok = runSequence(auto);

        drive.stop();
        telemetry.addLine(ok ? "Autonomous finished" : "Autonomous STOPPED EARLY");
        telemetry.addData("start", start.toString());
        telemetry.addData("final", odometry.getPose().toString());
        telemetry.update();

        // Keep the final numbers on the driver station.
        while (opModeIsActive()) {
            idle();
        }
    }

    /**
     * The actual routine. Each command returns false on timeout, which is
     * almost always caused by bad odometry constants.
     */
    private boolean runSequence(AutoDrive auto) {
        if (!auto.forwardCm(60)) {
            return fail("forwardCm(60)");
        }
        if (!auto.turnDeg(90)) {
            return fail("turnDeg(90)");
        }
        if (!auto.forwardCm(30)) {
            return fail("forwardCm(30)");
        }
        if (!auto.strafeRightCm(30)) {
            return fail("strafeRightCm(30)");
        }
        if (!auto.backCm(30)) {
            return fail("backCm(30)");
        }
        if (!auto.turnDeg(-90)) {
            return fail("turnDeg(-90)");
        }
        if (!auto.goToCm(0.0, 0.0, 0.0)) {
            return fail("goToCm(0, 0, 0)");
        }
        return true;
    }

    private boolean fail(String command) {
        telemetry.addLine("TIMEOUT: " + command);
        telemetry.addLine("Check odometry constants in pedro/Constants.java.");
        telemetry.update();
        return false;
    }
}
