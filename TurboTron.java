package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PID_Shooter.Flywheel;

@TeleOp
public class TurboTron extends OpMode {
    private static final double MAX_DRIVE_POWER = 0.60;
    private double targetRPM = 4900;
    Flywheel Fly;
    Flywheel getRPM;
    Flywheel currerntRPM;
    private DcMotor fl, fr, bl, br, Intake, Intook;
    private DcMotorEx bearing;

    private boolean lastLeftStickBtn = false;
    private boolean isFastSpeed = false;

    private VoltageSensor controlHubVoltageSensor;

    double Turr = 0;

    public static double HOME = 0;

    public static double kP = 0.02;

    public int StartTick;




    @Override
    public void init() {
        Fly = new Flywheel();
        Fly.init(hardwareMap);

        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        bearing = hardwareMap.get(DcMotorEx.class, "bearing");
        Intook = hardwareMap.get(DcMotor.class, "Intook");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");

        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Intook.setDirection(DcMotorSimple.Direction.REVERSE);
        bearing.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.REVERSE);
    }

    @Override
    public void loop() {


        if (gamepad1.left_stick_button && !lastLeftStickBtn) {
            isFastSpeed = !isFastSpeed;
        }
        lastLeftStickBtn = gamepad1.left_stick_button;
        if (gamepad2.a) StartTick = bearing.getCurrentPosition();


// Turret code n stuff
        int Tick = bearing.getCurrentPosition();
        int LeftTick = StartTick + 500;
        int RightTick = StartTick - 500;
        Turr = 0;

        if (gamepad1.left_bumper && Tick < LeftTick) Turr = 0.5;
        if (gamepad1.right_bumper && Tick > RightTick) Turr = -0.5;

        if(gamepad2.b) {
            if ( StartTick + 8 > Tick && Tick   > StartTick - 8)
            {Turr = 0;}

            else if (Tick > StartTick) {
                Turr = -0.5;
                if (Tick == 20 + StartTick) {
                    Turr = 0;
                }
            } else if (Tick < StartTick) {
                Turr = 0.5;
                if (Tick == 20 - StartTick) {
                    Turr = 0;
                }
            }
        }

        bearing.setPower(Turr);


        if (gamepad1.right_trigger > 0.1) {
            Fly.setMotorRPM(targetRPM);
        } else {
            Fly.stopMotors();
        }



        //Drive train assignment
        double speedDivider = isFastSpeed ? 2.0 : 1.0;
        double rx = (gamepad1.left_stick_x / speedDivider);
        double y = (gamepad1.left_stick_y / speedDivider);
        double x = (-gamepad1.right_stick_x / speedDivider);
        Intake.setPower(gamepad1.left_trigger);
        Intook.setPower(gamepad1.left_trigger);


        double FLpower = (-y - x + rx);
        double FRpower = (-y + x - rx);
        double BRpower = (y - x - rx);
        double BLpower = (y + x + rx);
        double peakPower = Math.max(
                Math.max(Math.abs(FLpower), Math.abs(FRpower)),
                Math.max(Math.abs(BLpower), Math.abs(BRpower)));
        double powerDivisor = Math.max(1.0, peakPower / MAX_DRIVE_POWER);

        fl.setPower(FLpower / powerDivisor);
        fr.setPower(FRpower / powerDivisor);
        bl.setPower(BLpower / powerDivisor);
        br.setPower(BRpower / powerDivisor);





        //Telemetry data
        telemetry.addData("RPM", Fly.getRPM());
        telemetry.addData("Start Turr:",StartTick);
        telemetry.addData("Bearing ticks", bearing.getCurrentPosition());
        telemetry.addData("Status", "Running");
        telemetry.addData("Team Number:", "32582");
        telemetry.addData("Speed mode:",speedDivider);
        telemetry.update();


    }





}


