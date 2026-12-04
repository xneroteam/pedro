package org.firstinspires.ftc.teamcode.path;

/**
 * One waypoint of a planned path.
 *
 * <p>Coordinates are inches in the field frame used everywhere else in this
 * project: +x away from the driver, +y to the left, heading counter-clockwise
 * positive. The web planner emits these values directly.
 */
public final class PathPoint {

    /** How the robot should travel from the previous point to this one. */
    public enum Mode {
        /** Translate and rotate at the same time, arriving at the final heading. */
        DIRECT,
        /** Face the direction of travel, drive straight, then turn to the final heading. */
        TURN_FIRST,
        /** Hold the current heading while driving, then turn to the final heading. */
        TURN_LAST,
        /** Turn in place. x and y are ignored. */
        ROTATE_ONLY
    }

    public final double xIn;
    public final double yIn;
    public final double headingRad;

    public final Mode mode;

    /** Hard limit for this segment. The segment fails if it takes longer. */
    public final long timeoutMs;

    /** Dwell after arriving, before the next segment starts. */
    public final long waitMs;

    /** Power cap for this segment, 0..1. */
    public final double maxPower;

    /**
     * @param xIn        target x, inches
     * @param yIn        target y, inches
     * @param headingDeg target heading, degrees, CCW positive
     * @param mode       how to travel to this point
     * @param timeoutMs  hard time limit for the segment
     * @param waitMs     dwell after arriving
     * @param maxPower   power cap, 0.10 .. 1.0
     */
    public PathPoint(double xIn, double yIn, double headingDeg, Mode mode,
                     long timeoutMs, long waitMs, double maxPower) {
        this.xIn = xIn;
        this.yIn = yIn;
        this.headingRad = normalize(Math.toRadians(headingDeg));
        this.mode = mode == null ? Mode.DIRECT : mode;
        this.timeoutMs = Math.max(100L, timeoutMs);
        this.waitMs = Math.max(0L, waitMs);
        this.maxPower = clamp(maxPower, 0.10, 1.0);
    }

    public double headingDeg() {
        return Math.toDegrees(headingRad);
    }

    private static double normalize(double angle) {
        double a = angle % (2.0 * Math.PI);
        if (a > Math.PI) {
            a -= 2.0 * Math.PI;
        } else if (a <= -Math.PI) {
            a += 2.0 * Math.PI;
        }
        return a;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    @Override
    public String toString() {
        return String.format("%s(%.1f, %.1f, %.1f deg, timeout %d ms, wait %d ms, power %.2f)",
                mode, xIn, yIn, headingDeg(), timeoutMs, waitMs, maxPower);
    }
}
