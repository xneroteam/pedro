package org.firstinspires.ftc.teamcode.auto;

/**
 * Tuning values for the cm-based autonomous commands.
 *
 * <p>Hardware names, pod geometry, encoder scale and motor directions all live
 * in {@code org.firstinspires.ftc.teamcode.pedro.Constants}. Only the motion
 * controller numbers are here.
 */
public final class AutoConfig {
    private AutoConfig() {
    }

    public static final double CM_PER_INCH = 2.54;

    // ------------------------------------------------------------------
    // Translation PID.
    //   - Too slow to start  -> raise TRANSLATION_KP
    //   - Overshoots / jitters -> lower TRANSLATION_KP or raise TRANSLATION_KD
    // ------------------------------------------------------------------
    public static final double TRANSLATION_KP = 0.10;
    public static final double TRANSLATION_KI = 0.0;
    public static final double TRANSLATION_KD = 0.0;

    // ------------------------------------------------------------------
    // Heading PID. Error is in radians, output is motor power.
    // ------------------------------------------------------------------
    public static final double HEADING_KP = 0.80;
    public static final double HEADING_KI = 0.0;
    public static final double HEADING_KD = 0.02;

    /** Highest power any single axis may command. */
    public static final double MAX_POWER = 0.80;

    /** How close is "arrived". 0.5 in ~= 1.3 cm. */
    public static final double POSITION_TOLERANCE_IN = 0.5;

    /** How close is "facing the right way". */
    public static final double HEADING_TOLERANCE_RAD = Math.toRadians(1.5);

    /**
     * Static friction makes a small PID output do nothing, so the robot stops
     * an inch short and the command times out. These are the smallest powers
     * that actually move the robot. Lower them if the robot jitters at the end
     * of a move.
     */
    public static final double MIN_MOVE_POWER = 0.10;
    public static final double MIN_TURN_POWER = 0.06;

    /** A command that takes longer than this gives up and returns false. */
    public static final long COMMAND_TIMEOUT_MS = 10000;
}
