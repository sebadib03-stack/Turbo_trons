package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class Husky {
    public HuskyLens Husky;
    public DcMotorEx bearing;

    private static final double TICKS_PER_REV = 28.0;

    // Starting velocity gains based on the bearing's previous 12 V gains.
    private static final double VELOCITY_P = 21.06;
    private static final double VELOCITY_I = 0.0;
    private static final double VELOCITY_D = 0.0;
    private static final double VELOCITY_F = 14.04;

    public void init(HardwareMap hwMap) {
        bearing = hwMap.get(DcMotorEx.class, "bearing");
        bearing.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bearing.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
        HuskyStopMotors();
    }

    public int getCurrentPosition() {
        return bearing.getCurrentPosition();
    }

    public void HuskySetMotorPower(double power) {
        if (bearing.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            bearing.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        bearing.setPower(Range.clip(power, -1.0, 1.0));
    }

    public double setPower(double power) {
        HuskySetMotorPower(power);
        return power;
    }

    // The SDK's power reading can represent a normalized speed request in velocity mode.
    public double getCommandedPower() {
        return bearing.getPower();
    }

    public void HuskyStopMotors() {
        HuskySetMotorPower(0.0);
    }

    public void setMotorRPM(double targetRPM) {
        if (!Double.isFinite(targetRPM) || targetRPM == 0.0) {
            HuskyStopMotors();
            return;
        }

        if (bearing.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            bearing.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        bearing.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
    }

    public double HuskygetTicksPerSec() {
        return bearing.getVelocity();
    }

    public double HuskygetRPM() {
        return HuskygetTicksPerSec() * 60.0 / TICKS_PER_REV;
    }

    public boolean isAtTargetRPM(double targetRPM, double toleranceRPM) {
        return Math.abs(targetRPM - HuskygetRPM()) <= toleranceRPM;
    }
}
