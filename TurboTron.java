package org.firstinspires.ftc.teamcode;

import android.os.Build;

import androidx.annotation.RequiresApi;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.PID_Shooter.Flywheel;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;

import java.util.Arrays;
import java.util.List;

@TeleOp
public class TurboTron extends OpMode {
    private int tick;
    private int speedDivider = 1;
    private double turretPower;
    private static final double MAX_DRIVE_POWER =   0.80;
    double targetRPM = 4400;
    private static final int CENTER_Y = 120;

    private static final int CENTER_X = 160;
    private static final int STOP_PIXELS = 10;
    private static final int RESUME_PIXELS = 18;
    private static final int FINE_AIM_PIXELS = 20;
    private static final double FINE_RPM_PER_PIXEL = 4.0;
    private static final double CATCHUP_RPM_PER_PIXEL = 12.0;
    private static final double MAX_TRACKING_RPM = 1000.0;

    private int trackedId = -1;
    private boolean centered = true;
    private boolean targetConfirmed;
    private Husky bearing;
    Flywheel Fly;
    private DcMotor fl, fr, bl, br, Intake, secondaryIntake;
    GoBildaPrismDriver prism;
    private boolean lastLeftStickBtn = false;
    private boolean isFastSpeed = false;
    private boolean lastDpadDown = false;
    private boolean RedBlue = false;
    private boolean lastDpadUp = false;
    private boolean autoTrack = false;

    public int StartTick;
    public HuskyLens Husky;
    List<Integer> blueTagIds = Arrays.asList(1, 2, 3, 4, 5, 6, 7, 8);
    List<Integer> redTagIds = Arrays.asList(9, 10, 11, 12, 13, 14, 15, 16);

    @Override
    public void init() {
        Fly = new Flywheel();
        Fly.init(hardwareMap);
        Husky = hardwareMap.get(HuskyLens.class, "HuskyLens");
        Husky.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        bearing = new Husky();
        bearing.init(hardwareMap);
        StartTick = bearing.getCurrentPosition();
        secondaryIntake = hardwareMap.get(DcMotor.class, "Intook");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Intake.setDirection(DcMotorSimple.Direction.REVERSE);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.REVERSE);

    }

    @RequiresApi(api = Build.VERSION_CODES.GINGERBREAD)
    @Override
    public void loop() {
        
        updateShooter();
        UpdateToggle();
        UpdateLights();
        
        List<Integer> teamTagIds = RedBlue ? blueTagIds : redTagIds;
        telemetry.addData("Tracking team", RedBlue ? "Blue" : "Red");
        int tick = bearing.getCurrentPosition();

        
        
        int leftLimit = StartTick + 500;
        int rightLimit = StartTick - 500;

        if (autoTrack) {
            HuskyLens.Block target = null;
            for (HuskyLens.Block block : Husky.blocks()) {
                if (!teamTagIds.contains(block.id)) {
                    continue;
                }
                if (block.id == trackedId) {
                    target = block;
                    break;
                }
                if (target == null) {
                    target = block;
                }
            }
            tick = bearing.getCurrentPosition();
            double trackingRPM = 0.0;
            String action;
            if (target == null) {
                targetConfirmed = false;
                centered = true;
                action = "No target";
            } else {
                telemetry.addData("Target ID", target.id);
                telemetry.addData("Target X", target.x);
                telemetry.addData("Target Y",target.y);
                if (!targetConfirmed || target.id != trackedId) {
                    // Require the same ID on the next read before moving.
                    trackedId = target.id;
                    targetConfirmed = true;
                    centered = true;
                    action = "Confirming tag";
                } else {
                    int errorX = CENTER_X - target.x;
                    int distanceX = Math.abs(errorX);
                    if (distanceX <= STOP_PIXELS) {
                        centered = true;
                    } else if (distanceX >= RESUME_PIXELS) {
                        centered = false;
                    }

                    if (centered) {
                        action = "Centered";
                    } else if ((errorX > 0 && tick >= leftLimit)
                            || (errorX < 0 && tick <= rightLimit)) {
                        action = "At travel limit";
                    } else {
                        // Add speed only for the portion beyond the fine aiming zone.
                        double fineRPM = FINE_RPM_PER_PIXEL * Math.min(distanceX, FINE_AIM_PIXELS);
                        double catchupRPM = CATCHUP_RPM_PER_PIXEL * Math.max(0, distanceX - FINE_AIM_PIXELS);
                        double speed = Math.min(MAX_TRACKING_RPM, fineRPM + catchupRPM);
                        trackingRPM = Math.copySign(speed, errorX);
                        action = errorX > 0 ? "Turning left" : "Turning right";
                    }
                }
            }
            bearing.setMotorRPM(trackingRPM);
            telemetry.addData("Action", action);
            telemetry.addData("Turret target RPM", trackingRPM);
            telemetry.addData("Turret actual RPM", bearing.HuskygetRPM());
        } else {
            trackedId = -1;
            targetConfirmed = false;
            centered = true;
            int Tick = bearing.getCurrentPosition();
            ManualTurr();

            
            bearing.HuskySetMotorPower(turretPower);
        }
        TurrReset();
        UpdateDriveTrain();

        //Telemetry data
        telemetry.addData("Turret home ticks", StartTick);
        telemetry.addData("Bearing ticks", tick);
        telemetry.addData("Status", "Running");
        telemetry.addData("Team Number:", "32582");
        telemetry.addData("Speed mode:", speedDivider);
        telemetry.update();


    }

    private void updateShooter() {
        boolean reverse = gamepad1.dpad_left;
        double intakePower = reverse ? -1.0 : gamepad1.left_trigger;
        Intake.setPower(intakePower);
        secondaryIntake.setPower(intakePower);

        if (reverse) {
            Fly.setMotorPower(-1.0);
        } else if (gamepad1.right_trigger > 0.1) {
            Fly.setMotorRPM(targetRPM);
        } else {
            Fly.stopMotors();
        }

        telemetry.addData("RPM", Fly.getRPM());
    }
    private void UpdateToggle(){
        if (gamepad2.dpad_down && !lastDpadDown) {
            RedBlue = !RedBlue;
        }
        lastDpadDown = gamepad2.dpad_down;

        if (gamepad1.dpad_up && !lastDpadUp) {
            autoTrack = !autoTrack;
        }
        lastDpadUp = gamepad1.dpad_up;

        if (gamepad1.left_stick_button && !lastLeftStickBtn) {
            isFastSpeed = !isFastSpeed;
        }
        lastLeftStickBtn = gamepad1.left_stick_button;
    }
    private  void UpdateLights(){ if (RedBlue){prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_1);}
        else if(!RedBlue) {prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);}
        else if (gamepad1.dpad_left){prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_2);}}
    private void UpdateDriveTrain(){double speedDivider = isFastSpeed ? 2.0 : 1.0;
        double rx = (gamepad1.left_stick_x / speedDivider);
        double y = (gamepad1.left_stick_y / speedDivider);
        double x = (-gamepad1.right_stick_x / speedDivider);


        double frontLeftPower = (-y - x + rx);
        double frontRightPower = (-y + x - rx);
        double backRightPower = (y - x - rx);
        double backLeftPower = (y + x + rx);
        double peakPower = Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
        double powerDivisor = Math.max(1.0, peakPower / MAX_DRIVE_POWER);

        fl.setPower(frontLeftPower / powerDivisor);
        fr.setPower(frontRightPower / powerDivisor);
        bl.setPower(backLeftPower / powerDivisor);
        br.setPower(backRightPower / powerDivisor);}

    private void ManualTurr(){
        int tick = bearing.getCurrentPosition();
        int LeftTick = StartTick + 500;
        int RightTick = StartTick - 500;
        double turretPower = 0;
        if (gamepad1.left_bumper && tick < LeftTick) turretPower = 0.5;
        if (gamepad1.right_bumper && tick > RightTick) turretPower = -0.5;
    }
    private void TurrReset(){
        if (gamepad1.b) {
        if (StartTick + 8 > tick && tick > StartTick - 8) {
            turretPower = 0;
        } else if (tick > StartTick) {
            turretPower = -0.5;
            if (tick == 20 + StartTick) {
                turretPower = 0;
            }
        } else if (tick < StartTick) {
            turretPower = 0.5;
            if (tick == 20 - StartTick) {
                turretPower = 0;
            }
        }
    }
        if (gamepad2.a) {
            StartTick = tick;
        }
    }


}
