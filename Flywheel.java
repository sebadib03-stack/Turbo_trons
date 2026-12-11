// Declares the folder/package where this file lives inside your FTC project
package org.firstinspires.ftc.teamcode.PID_Shooter;

// Imports the standard FTC motor interface (used for RunModes and ZeroPowerBehavior)
import com.qualcomm.robotcore.hardware.DcMotor;
// Imports the extended FTC motor class (needed for reading encoder velocity in ticks/sec)
import com.qualcomm.robotcore.hardware.DcMotorEx;
// Imports HardwareMap, which connects your Java code to the Driver Station's robot configuration
import com.qualcomm.robotcore.hardware.HardwareMap;
// Imports VoltageSensor so we can read the battery's live voltage
import com.qualcomm.robotcore.hardware.VoltageSensor;
// Imports Range utility so we can safely clamp motor power between -1.0 and 1.0
import com.qualcomm.robotcore.util.Range;

// Defines the public Flywheel blueprint/class so other OpModes (like TurboTron) can use it
public class Flywheel {
    // Declares the extended motor variable that will control the flywheel
    public DcMotorEx Fly;
    // Declares a private sensor variable to read battery voltage (only accessible inside this class)
    private VoltageSensor voltageSensor;

    // Velocity feedforward gain: how much power is needed per 1 RPM of target speed
    public double kV = 0.00013;
    // Static friction gain: minimum power needed just to overcome friction and start spinning
    public double kS = 0.05;
    // Proportional feedback gain: how aggressively the motor reacts to RPM error
    public double kP = 0.0001;

    // Constant (unchangeable) reference voltage (12.0V) shared across the class for battery compensation
    private static final double NOMINAL_VOLTAGE = 12.0;
    // Constant number of encoder ticks in one full rotation of a bare goBILDA 6000 RPM motor
    private static final double TICKS_PER_REV = 28.0;

    // Setup method called once during OpMode init() to link hardware devices
    public void init(HardwareMap hwMap) {
        // Finds the motor configured as "Flywheel" on the Robot Controller and assigns it to Fly
        Fly = hwMap.get(DcMotorEx.class, "Flywheel");
        // Runs the motor using raw voltage/power (-1 to 1) instead of the hub's built-in PID controller
        Fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Lets the flywheel spin freely (coast) instead of braking when power is set to 0
        Fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Automatically grabs the first available voltage sensor (the Control Hub's built-in sensor)
        voltageSensor = hwMap.voltageSensor.iterator().next();
    } // Ends the init() method

    // Method to safely set raw motor power
    public void setMotorPower(double power) {
        // Clamps power so it never exceeds -1.0 or +1.0, then sends it to the motor
        Fly.setPower(Range.clip(power, -1.0, 1.0));
    } // Ends the setMotorPower() method

    // Helper method to completely turn off power to the flywheel
    public void stopMotors() {
        // Sets motor power to 0.0 (because of FLOAT mode, it will coast smoothly to a stop)
        Fly.setPower(0.0);
    } // Ends the stopMotors() method

    // Main closed-loop control method that calculates power needed to reach and hold targetRPM
    public void setMotorRPM(double targetRPM) {
        // Safety check: if the target speed is 0 or negative...
        if (targetRPM <= 0) {
            // ...cut motor power completely instead of applying kS idle power...
            stopMotors();
            // ...and exit the method immediately
            return;
        } // Ends the if-statement

        // Reads the flywheel's current speed in RPM
        double currentRPM = getRPM();
        // Calculates how far off we are (positive = too slow, negative = too fast)
        double error = targetRPM - currentRPM;

        // Feedforward (ff): predicts the steady power needed to maintain targetRPM
        double ff = (kV * targetRPM) + kS;
        // Feedback (fb): adds extra corrective power based on how big the current error is
        double fb = error * kP;
        // Combines feedforward and feedback into one raw power command
        double rawPower = ff + fb;

        // Reads the battery's current live voltage from the Control Hub
        double currentVoltage = voltageSensor.getVoltage();
        // Scales rawPower up or down so a 13.5V battery and a 12.0V battery produce the exact same RPM
        double compensatedPower = rawPower * (NOMINAL_VOLTAGE / currentVoltage);

        // Sends the final voltage-compensated power to the flywheel motor
        setMotorPower(compensatedPower);
    } // Ends the setMotorRPM() method

    // Helper method that reads raw encoder speed from the motor
    public double getTicksPerSec() {
        // Returns the current motor velocity in encoder ticks per second
        return Fly.getVelocity();
    } // Ends the getTicksPerSec() method

    // Converts raw encoder velocity (ticks/sec) into Revolutions Per Minute (RPM)
    public double getRPM() {
        // Divides ticks/sec by 28.0 to get revolutions/sec, then multiplies by 60.0 to get RPM
        return (getTicksPerSec() / TICKS_PER_REV) * 60.0;
    } // Ends the getRPM() method

    // Checks whether the flywheel is within an acceptable RPM window of the goal speed
    public boolean isAtTargetRPM(double targetRPM, double toleranceRPM) {
        // Returns true if the absolute difference between target and actual RPM is <= toleranceRPM
        return Math.abs(targetRPM - getRPM()) <= toleranceRPM;
    } // Ends the isAtTargetRPM() method
} // Ends the Flywheel class
