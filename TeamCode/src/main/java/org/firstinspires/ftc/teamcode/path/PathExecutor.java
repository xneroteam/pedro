package org.firstinspires.ftc.teamcode.path;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.auto.Pose2D;
import org.firstinspires.ftc.teamcode.auto.ThreeWheelOdometry;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Runs an {@link AutoPath} segment by segment and records how long each one took.
 *
 * <p>Each segment has its own timeout, so a bad waypoint aborts the path instead
 * of hanging the OpMode. Waits ({@code waitMs}) are measured separately from the
 * movement time.
 */
public final class PathExecutor {

    public static final class SegmentTiming {
        public final int index;
        public final PathPoint.Mode mode;
        public final boolean success;
        public final long moveMs;
        public final long waitMs;
        public final Pose2D from;
        public final Pose2D to;

        SegmentTiming(int index, PathPoint.Mode mode, boolean success, long moveMs, long waitMs,
                      Pose2D from, Pose2D to) {
            this.index = index;
            this.mode = mode;
            this.success = success;
            this.moveMs = moveMs;
            this.waitMs = waitMs;
            this.from = from;
            this.to = to;
        }
    }

    public static final class Result {
        public final boolean success;
        public final int completed;
        public final int failedIndex;
        public final long totalMs;
        public final List<SegmentTiming> segments;

        Result(boolean success, int completed, int failedIndex, long totalMs,
               List<SegmentTiming> segments) {
            this.success = success;
            this.completed = completed;
            this.failedIndex = failedIndex;
            this.totalMs = totalMs;
            this.segments = Collections.unmodifiableList(new ArrayList<>(segments));
        }

        /** One-line summary, handy for telemetry. */
        public String timingSummary() {
            StringBuilder sb = new StringBuilder();
            for (SegmentTiming s : segments) {
                if (sb.length() > 0) {
                    sb.append(" | ");
                }
                sb.append(s.index + 1).append(':').append(s.moveMs).append("ms");
            }
            return sb.toString();
        }
    }

    private final LinearOpMode opMode;
    private final AutoDrive auto;
    private final ThreeWheelOdometry odometry;

    public PathExecutor(LinearOpMode opMode, AutoDrive auto, ThreeWheelOdometry odometry) {
        this.opMode = opMode;
        this.auto = auto;
        this.odometry = odometry;
    }

    /** Places the robot at the path's start pose and drives every segment. */
    public Result run(AutoPath path) {
        odometry.setPose(path.start.x, path.start.y, path.start.heading);

        long pathStart = System.currentTimeMillis();
        List<SegmentTiming> timings = new ArrayList<>();
        int completed = 0;
        int failedIndex = -1;

        for (int i = 0; i < path.points.size(); i++) {
            PathPoint point = path.points.get(i);

            odometry.update();
            Pose2D from = odometry.getPose();

            long moveStart = System.currentTimeMillis();
            long deadline = moveStart + point.timeoutMs;
            boolean ok = execute(point, from, deadline);
            long moveMs = System.currentTimeMillis() - moveStart;

            odometry.update();
            Pose2D to = odometry.getPose();

            timings.add(new SegmentTiming(i, point.mode, ok, moveMs, point.waitMs, from, to));

            if (!ok) {
                failedIndex = i;
                break;
            }

            completed++;

            if (point.waitMs > 0) {
                auto.waitMillis(point.waitMs);
            }

            if (!opMode.opModeIsActive()) {
                break;
            }
        }

        auto.stop();
        long totalMs = System.currentTimeMillis() - pathStart;
        boolean success = failedIndex < 0 && completed == path.points.size();
        return new Result(success, completed, failedIndex, totalMs, timings);
    }

    private boolean execute(PathPoint p, Pose2D from, long deadline) {
        switch (p.mode) {
            case TURN_FIRST:
                return turnFirst(p, from, deadline);

            case TURN_LAST:
                return turnLast(p, from, deadline);

            case ROTATE_ONLY:
                return move(from.x, from.y, p.headingRad, deadline, p.maxPower);

            case DIRECT:
            default:
                return move(p.xIn, p.yIn, p.headingRad, deadline, p.maxPower);
        }
    }

    private boolean turnFirst(PathPoint p, Pose2D from, long deadline) {
        double dx = p.xIn - from.x;
        double dy = p.yIn - from.y;
        double distance = Math.hypot(dx, dy);

        if (distance > 0.25) {
            double face = Math.atan2(dy, dx);
            if (!move(from.x, from.y, face, deadline, p.maxPower)) {
                return false;
            }
            if (!move(p.xIn, p.yIn, face, deadline, p.maxPower)) {
                return false;
            }
        }
        return move(p.xIn, p.yIn, p.headingRad, deadline, p.maxPower);
    }

    private boolean turnLast(PathPoint p, Pose2D from, long deadline) {
        if (!move(p.xIn, p.yIn, from.heading, deadline, p.maxPower)) {
            return false;
        }
        return move(p.xIn, p.yIn, p.headingRad, deadline, p.maxPower);
    }

    /** Runs one move but never past the segment deadline. */
    private boolean move(double x, double y, double headingRad, long deadline, double maxPower) {
        long remaining = deadline - System.currentTimeMillis();
        if (remaining <= 0L) {
            return false;
        }
        return auto.goToIn(x, y, headingRad, remaining, maxPower);
    }
}
