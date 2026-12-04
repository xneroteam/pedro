package org.firstinspires.ftc.teamcode.auto;

/**
 * Field pose.
 *
 * x and y are inches.
 * heading is radians, counter-clockwise positive.
 */
public class Pose2D {
    public final double x;
    public final double y;
    public final double heading;

    public Pose2D(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public Pose2D copy() {
        return new Pose2D(x, y, heading);
    }

    @Override
    public String toString() {
        return String.format("Pose2D{x=%.2f in, y=%.2f in, heading=%.1f deg}",
                x, y, Math.toDegrees(heading));
    }
}
