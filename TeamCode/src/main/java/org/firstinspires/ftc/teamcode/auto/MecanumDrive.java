package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Robot-centric mecanum drive.
 *
 * <p>Motor names and directions come from {@link Constants#drivetrainConfig},
 * so this matches whatever the Pedro tuner set up.
 *
 * <p>{@code setPowers(forward, strafe, turn)}:
 * <ul>
 *   <li>forward &gt; 0 moves the robot forward</li>
 *   <li>strafe &gt; 0 moves the robot left</li>
 *   <li>turn &gt; 0 rotates counter-clockwise</li>
 * </ul>
 */
public class MecanumDrive {
    private final DcMotorEx leftFront;
    private final DcMotorEx rightFront;
    private final DcMotorEx leftBack;
    private final DcMotorEx rightBack;

    private final DcMotorEx[] motors;

    public MecanumDrive(HardwareMap hardwareMap) {
        MecanumConfig config = Constants.drivetrainConfig;

        leftFront = hardwareMap.get(DcMotorEx.class, config.frontLeftName.get());
        rightFront = hardwareMap.get(DcMotorEx.class, config.frontRightName.get());
        leftBack = hardwareMap.get(DcMotorEx.class, config.backLeftName.get());
        rightBack = hardwareMap.get(DcMotorEx.class, config.backRightName.get());

        leftFront.setDirection(config.frontLeftDirection.get());
        rightFront.setDirection(config.frontRightDirection.get());
        leftBack.setDirection(config.backLeftDirection.get());
        rightBack.setDirection(config.backRightDirection.get());

        motors = new DcMotorEx[]{leftFront, rightFront, leftBack, rightBack};
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void setPowers(double forward, double strafe, double turn) {
        // Same mixing as Pedro's Mecanum drivetrain.
        double fl = forward - strafe - turn;
        double fr = forward + strafe + turn;
        double bl = forward + strafe - turn;
        double br = forward - strafe + turn;

        double max = 1.0;
        max = Math.max(max, Math.abs(fl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(br));

        leftFront.setPower(fl / max);
        rightFront.setPower(fr / max);
        leftBack.setPower(bl / max);
        rightBack.setPower(br / max);
    }

    public void stop() {
        for (DcMotorEx motor : motors) {
            motor.setPower(0.0);
        }
    }

    /** Restores the drive motors to normal after an emergency stop. */
    public void setBrakeMode() {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** Free-spins the wheels so you can push the robot by hand. */
    public void setFloatMode() {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }
}
