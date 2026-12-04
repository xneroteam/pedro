package org.firstinspires.ftc.teamcode.path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.auto.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.Pose2D;
import org.firstinspires.ftc.teamcode.auto.ThreeWheelOdometry;

/**
 * Runs whatever path is in {@link #PATH}.
 *
 * <p>Open {@code path-planner.html} in a browser, build the path, press
 * "Copy Java", and paste it over the block below. Positions are inches,
 * headings are degrees (counter-clockwise positive).
 */
@Autonomous(name = "Path Auto (planner)", group = "Auto")
public class PathAuto extends LinearOpMode {

    // =====================================================================
    // ===== PASTE THE GENERATED PATH BELOW THIS LINE ======================
    // =====================================================================
    private static final AutoPath PATH = AutoPath.builder("Example path")
            .start(12.00, 12.00, 90.00)
            .add(12.00, 96.00, 90.00, PathPoint.Mode.DIRECT, 8000L, 0L, 0.80)
            .add(36.00, 96.00, 90.00, PathPoint.Mode.TURN_FIRST, 8000L, 300L, 0.80)
            .add(36.00, 60.00, 90.00, PathPoint.Mode.TURN_LAST, 8000L, 0L, 0.80)
            .add(36.00, 60.00, 180.00, PathPoint.Mode.ROTATE_ONLY, 4000L, 0L, 0.70)
            .add(84.00, 36.00, 180.00, PathPoint.Mode.DIRECT, 10000L, 0L, 0.85)
            .build();
    // =====================================================================
    // ===== PASTE THE GENERATED PATH ABOVE THIS LINE ======================
    // =====================================================================

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        ThreeWheelOdometry odometry = new ThreeWheelOdometry(hardwareMap);
        AutoDrive auto = new AutoDrive(this, drive, odometry);
        PathExecutor executor = new PathExecutor(this, auto, odometry);

        telemetry.addLine("Path: " + PATH.name);
        telemetry.addData("start", PATH.start.toString());
        telemetry.addData("checkpoints", PATH.points.size());
        telemetry.addLine("Place the robot on the start pose, then press START.");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        PathExecutor.Result result = executor.run(PATH);
        drive.stop();

        odometry.update();
        Pose2D end = odometry.getPose();

        telemetry.addLine(result.success
                ? "PATH COMPLETE"
                : "PATH FAILED at checkpoint " + (result.failedIndex + 1));

        telemetry.addData("total / planned",
                "%.2f s / %.2f s",
                result.totalMs / 1000.0,
                estimatedSeconds(PATH));

        telemetry.addData("checkpoints", "%d / %d", result.completed, PATH.points.size());
        telemetry.addData("segment times", result.timingSummary());
        telemetry.addData("final pose", end.toString());

        telemetry.update();

        // Keep the result on screen until the match/auto period ends.
        while (opModeIsActive()) {
            idle();
        }
    }

    /**
     * Rough planning estimate: distance at 24 in/s plus turns at 180 deg/s,
     * plus any waits. Only used for the telemetry comparison.
     */
    private static double estimatedSeconds(AutoPath path) {
        final double speed = 24.0;
        final double turnRate = 180.0;

        double seconds = 0.0;
        double px = path.start.x;
        double py = path.start.y;
        double ph = path.start.heading;

        for (PathPoint p : path.points) {
            double distance = Math.hypot(p.xIn - px, p.yIn - py);
            double turn = Math.abs(normalizeDeg(Math.toDegrees(p.headingRad - ph)));
            switch (p.mode) {
                case TURN_FIRST: {
                    double face = Math.atan2(p.yIn - py, p.xIn - px);
                    double pre = Math.abs(normalizeDeg(Math.toDegrees(face - ph)));
                    double post = Math.abs(normalizeDeg(Math.toDegrees(p.headingRad - face)));
                    seconds += pre / turnRate + distance / speed + post / turnRate;
                    break;
                }
                case TURN_LAST:
                    seconds += distance / speed + turn / turnRate;
                    break;
                case ROTATE_ONLY:
                    seconds += turn / turnRate;
                    break;
                case DIRECT:
                default:
                    seconds += Math.max(distance / speed, turn / turnRate);
                    break;
            }
            seconds += p.waitMs / 1000.0;
            px = p.xIn;
            py = p.yIn;
            ph = p.headingRad;
        }
        return seconds;
    }

    private static double normalizeDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        } else if (d <= -180.0) {
            d += 360.0;
        }
        return d;
    }
}
