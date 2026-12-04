package org.firstinspires.ftc.teamcode.path;

import org.firstinspires.ftc.teamcode.auto.AutoConfig;
import org.firstinspires.ftc.teamcode.auto.Pose2D;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * An ordered list of waypoints plus the pose the robot starts from.
 *
 * <p>This class is intentionally data only. The web planner generates a
 * {@code builder(...)} block you can paste into an OpMode; {@link PathExecutor}
 * runs it.
 */
public final class AutoPath {
    public final String name;
    public final Pose2D start;
    public final List<PathPoint> points;

    private AutoPath(String name, Pose2D start, List<PathPoint> points) {
        this.name = name;
        this.start = start;
        this.points = Collections.unmodifiableList(new ArrayList<>(points));
    }

    public static Builder builder(String name) {
        return new Builder(name);
    }

    public static final class Builder {
        private final String name;
        private double startX;
        private double startY;
        private double startHeadingRad;
        private final List<PathPoint> points = new ArrayList<>();

        private Builder(String name) {
            this.name = name;
        }

        /** Where the robot sits on the field when START is pressed. */
        public Builder start(double xIn, double yIn, double headingDeg) {
            this.startX = xIn;
            this.startY = yIn;
            this.startHeadingRad = Math.toRadians(headingDeg);
            return this;
        }

        /** Adds a waypoint with explicit timing and power. */
        public Builder add(double xIn, double yIn, double headingDeg, PathPoint.Mode mode,
                           long timeoutMs, long waitMs, double maxPower) {
            points.add(new PathPoint(xIn, yIn, headingDeg, mode, timeoutMs, waitMs, maxPower));
            return this;
        }

        /** Adds a waypoint using the default timing and power. */
        public Builder add(double xIn, double yIn, double headingDeg, PathPoint.Mode mode) {
            return add(xIn, yIn, headingDeg, mode,
                    AutoConfig.COMMAND_TIMEOUT_MS, 0L, AutoConfig.MAX_POWER);
        }

        public AutoPath build() {
            if (points.isEmpty()) {
                throw new IllegalStateException("Path \"" + name + "\" has no waypoints.");
            }
            return new AutoPath(name, new Pose2D(startX, startY, startHeadingRad), points);
        }
    }
}
