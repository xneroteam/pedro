package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * High-level centimetre-based autonomous commands.
 *
 * <p>Field frame: +x forward at the starting orientation, +y left at the starting
 * orientation, heading counter-clockwise positive. Field x/y are in inches,
 * heading in radians. The public commands take cm and degrees.
 *
 * <p>Every public command blocks until it finishes, and returns {@code true} on
 * success or {@code false} on timeout / stop.
 *
 * <pre>
 * AutoDrive auto = new AutoDrive(this, drive, odometry);
 * auto.forwardCm(30);
 * auto.strafeLeftCm(20);
 * auto.turnDeg(90);
 * auto.backCm(10);
 * </pre>
 */
public class AutoDrive {
    private final LinearOpMode opMode;
    private final MecanumDrive drive;
    private final ThreeWheelOdometry odometry;

    private final PidController forwardPid = new PidController(
            AutoConfig.TRANSLATION_KP,
            AutoConfig.TRANSLATION_KI,
            AutoConfig.TRANSLATION_KD
    );
    private final PidController strafePid = new PidController(
            AutoConfig.TRANSLATION_KP,
            AutoConfig.TRANSLATION_KI,
            AutoConfig.TRANSLATION_KD
    );
    private final PidController headingPid = new PidController(
            AutoConfig.HEADING_KP,
            AutoConfig.HEADING_KI,
            AutoConfig.HEADING_KD
    );

    public AutoDrive(LinearOpMode opMode, MecanumDrive drive, ThreeWheelOdometry odometry) {
        this.opMode = opMode;
        this.drive = drive;
        this.odometry = odometry;
    }

    // ------------------------------------------------------------------
    // Robot-relative commands
    // ------------------------------------------------------------------

    /** Moves forward {@code cm}, keeping the current heading. */
    public boolean forwardCm(double cm) {
        return moveRobotRelativeCm(cm, 0.0, 0.0);
    }

    /** Moves backward {@code cm}, keeping the current heading. */
    public boolean backCm(double cm) {
        return forwardCm(-cm);
    }

    /** Strafes left {@code cm}, keeping the current heading. */
    public boolean strafeLeftCm(double cm) {
        return moveRobotRelativeCm(0.0, cm, 0.0);
    }

    /** Strafes right {@code cm}, keeping the current heading. */
    public boolean strafeRightCm(double cm) {
        return moveRobotRelativeCm(0.0, -cm, 0.0);
    }

    /** Turns in place by {@code degrees}. Positive is counter-clockwise. */
    public boolean turnDeg(double degrees) {
        return moveRobotRelativeCm(0.0, 0.0, degrees);
    }

    /**
     * Moves relative to the robot's current pose.
     *
     * <p>{@code moveRobotRelativeCm(30, 10, 15)} means: 30 cm forward,
     * 10 cm left, and turn 15 degrees counter-clockwise, all at once.
     */
    public boolean moveRobotRelativeCm(double forwardCm, double strafeLeftCm, double turnDegrees) {
        odometry.update();
        Pose2D p = odometry.getPose();

        double forwardIn = forwardCm / AutoConfig.CM_PER_INCH;
        double strafeIn = strafeLeftCm / AutoConfig.CM_PER_INCH;

        double cos = Math.cos(p.heading);
        double sin = Math.sin(p.heading);

        double targetX = p.x + forwardIn * cos - strafeIn * sin;
        double targetY = p.y + forwardIn * sin + strafeIn * cos;
        double targetHeading = p.heading + Math.toRadians(turnDegrees);

        return goToIn(targetX, targetY, targetHeading);
    }

    // ------------------------------------------------------------------
    // Field-relative commands
    // ------------------------------------------------------------------

    /** Drives to an absolute field position in cm and heading in degrees. */
    public boolean goToCm(double xCm, double yCm, double headingDegrees) {
        return goToCm(xCm, yCm, headingDegrees, AutoConfig.COMMAND_TIMEOUT_MS, AutoConfig.MAX_POWER);
    }

    /** Drives to a field position in cm with an explicit timeout and power cap. */
    public boolean goToCm(double xCm, double yCm, double headingDegrees, long timeoutMs, double maxPower) {
        return goToIn(
                xCm / AutoConfig.CM_PER_INCH,
                yCm / AutoConfig.CM_PER_INCH,
                Math.toRadians(headingDegrees),
                timeoutMs,
                maxPower
        );
    }

    /** Turns to an absolute field heading in degrees. */
    public boolean turnToDeg(double degrees) {
        return turnToDeg(degrees, AutoConfig.COMMAND_TIMEOUT_MS, AutoConfig.MAX_POWER);
    }

    /** Turns to an absolute field heading in degrees with an explicit timeout. */
    public boolean turnToDeg(double degrees, long timeoutMs, double maxPower) {
        odometry.update();
        Pose2D p = odometry.getPose();
        return goToIn(p.x, p.y, Math.toRadians(degrees), timeoutMs, maxPower);
    }

    /** Drives to an absolute field pose in inches and radians. */
    public boolean goToIn(double targetX, double targetY, double targetHeading) {
        return goToIn(targetX, targetY, targetHeading,
                AutoConfig.COMMAND_TIMEOUT_MS, AutoConfig.MAX_POWER);
    }

    /**
     * Core controller: drives to a field pose in inches / radians.
     *
     * <p>If the target is already inside tolerance it returns immediately.
     * That guard also prevents zero-length moves from reaching a
     * vector-normalisation step, which is the usual source of the
     * "no nonzero value" error.
     *
     * @param timeoutMs give up after this many milliseconds
     * @param maxPower  clamp on any single motor axis, 0..1
     */
    public boolean goToIn(double targetX, double targetY, double targetHeading,
                          long timeoutMs, double maxPower) {
        forwardPid.reset();
        strafePid.reset();
        headingPid.reset();

        long startMs = System.currentTimeMillis();
        long lastNanos = System.nanoTime();
        double powerCap = PidController.clamp(maxPower, 0.0, 1.0);

        while (opMode.opModeIsActive()
                && System.currentTimeMillis() - startMs < timeoutMs) {

            odometry.update();
            Pose2D p = odometry.getPose();

            double errorX = targetX - p.x;
            double errorY = targetY - p.y;
            double errorHeading = ThreeWheelOdometry.wrapAngle(targetHeading - p.heading);
            double distance = Math.hypot(errorX, errorY);

            if (distance <= AutoConfig.POSITION_TOLERANCE_IN
                    && Math.abs(errorHeading) <= AutoConfig.HEADING_TOLERANCE_RAD) {
                drive.stop();
                return true;
            }

            long now = System.nanoTime();
            double dt = (now - lastNanos) / 1.0e9;
            lastNanos = now;
            if (dt <= 0.0 || dt > 0.10) {
                dt = 0.02;
            }

            // Convert the field-relative error into robot-relative error.
            double cos = Math.cos(p.heading);
            double sin = Math.sin(p.heading);
            double forwardError = errorX * cos + errorY * sin;
            double strafeError = -errorX * sin + errorY * cos;

            double forward = forwardPid.calculate(forwardError, dt);
            double strafe = strafePid.calculate(strafeError, dt);
            double turn = headingPid.calculate(errorHeading, dt);

            // Do not let tiny residual errors make the robot creep.
            if (distance < AutoConfig.POSITION_TOLERANCE_IN) {
                forward = 0.0;
                strafe = 0.0;
            }
            if (Math.abs(errorHeading) < AutoConfig.HEADING_TOLERANCE_RAD) {
                turn = 0.0;
            }

            // Beat static friction so the command can actually finish.
            forward = withMinPower(forward, forwardError,
                    AutoConfig.POSITION_TOLERANCE_IN, AutoConfig.MIN_MOVE_POWER);
            strafe = withMinPower(strafe, strafeError,
                    AutoConfig.POSITION_TOLERANCE_IN, AutoConfig.MIN_MOVE_POWER);
            turn = withMinPower(turn, errorHeading,
                    AutoConfig.HEADING_TOLERANCE_RAD, AutoConfig.MIN_TURN_POWER);

            double max = Math.max(
                    Math.abs(forward),
                    Math.max(Math.abs(strafe), Math.abs(turn))
            );
            if (max > powerCap) {
                forward = forward / max * powerCap;
                strafe = strafe / max * powerCap;
                turn = turn / max * powerCap;
            }

            drive.setPowers(forward, strafe, turn);
            opMode.idle();
        }

        drive.stop();
        return false;
    }

    /**
     * Returns 0 inside the tolerance, otherwise keeps the PID output at or
     * above {@code minPower} so friction cannot hold the robot short of target.
     */
    private static double withMinPower(double power, double error, double tolerance, double minPower) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        if (Math.abs(power) >= minPower) {
            return power;
        }
        return Math.copySign(minPower, error);
    }

    /** Short blocking pause that still responds to the STOP button. */
    public void waitSeconds(double seconds) {
        waitMillis((long) (seconds * 1000.0));
    }

    /** Short blocking pause that still responds to the STOP button. */
    public void waitMillis(long millis) {
        long end = System.currentTimeMillis() + Math.max(0, millis);
        while (opMode.opModeIsActive() && System.currentTimeMillis() < end) {
            opMode.idle();
        }
    }

    public void stop() {
        drive.stop();
    }

    public MecanumDrive drive() {
        return drive;
    }

    public ThreeWheelOdometry odometry() {
        return odometry;
    }
}
