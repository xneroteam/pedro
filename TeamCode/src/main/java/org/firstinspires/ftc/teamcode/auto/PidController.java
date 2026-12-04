package org.firstinspires.ftc.teamcode.auto;

/**
 * Small PID controller with integral clamping.
 */
public class PidController {
    private final double kP;
    private final double kI;
    private final double kD;
    private final double integralLimit;

    private double integral;
    private double lastError;
    private boolean hasLastError;

    public PidController(double kP, double kI, double kD) {
        this(kP, kI, kD, 2.0);
    }

    public PidController(double kP, double kI, double kD, double integralLimit) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.integralLimit = Math.abs(integralLimit);
    }

    public double calculate(double error, double dtSeconds) {
        if (dtSeconds <= 0.0) {
            dtSeconds = 0.02;
        }

        integral += error * dtSeconds;
        integral = clamp(integral, -integralLimit, integralLimit);

        double derivative = 0.0;
        if (hasLastError) {
            derivative = (error - lastError) / dtSeconds;
        }

        lastError = error;
        hasLastError = true;

        return kP * error + kI * integral + kD * derivative;
    }

    public void reset() {
        integral = 0.0;
        lastError = 0.0;
        hasLastError = false;
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
