package org.firstinspires.ftc.teamcode;



import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.PID_Shooter.Flywheel;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;

import java.util.Arrays;
import java.util.List;

@TeleOp
public class Turret_test extends OpMode {
    private int tick;
    double speedDivider;
    private double turretPower;
    private static final double MAX_DRIVE_POWER =   0.80;
    double targetRPM = 4400;
    private static final int CENTER_Y = 120;
    double trackingRPM;
    String actionX;
    String actionY;
    private static final int CENTER_X = 160;
    private static final int STOP_PIXELS = 10;
    private static final int RESUME_PIXELS = 18;
    private static final int FINE_AIM_PIXELS = 20;
    private static final double FINE_RPM_PER_PIXEL = 4.0;
    private static final double CATCHUP_RPM_PER_PIXEL = 12.0;
    private static final double MAX_TRACKING_RPM = 1000.0;
    HuskyLens.Block target;

    private int trackedId = -1;
    private boolean centered = true;
    private boolean centeredY = true;
    private boolean targetConfirmed;
    private Husky bearing;
    double ControlYRPM;
    Flywheel Fly;
    private DcMotor fl, fr, bl, br, Intake, secondaryIntake;
    private Servo ControlY, Hood;
    GoBildaPrismDriver prism;
    private boolean lastLeftStickBtn = false;
    private boolean isFastSpeed = false;
    private boolean lastDpadDown = false;
    private boolean RedBlue = false;
    private boolean lastDpadUp = false;
    private boolean autoTrack = false;
    int leftLimit;
    int rightLimit;
    double DownLimit;
    double UpLimit;
    double StartHood;

     public int StartTick;
    public HuskyLens Husky;
    List<Integer> blueTagIds = Arrays.asList(1, 2, 3, 4, 5, 6, 7, 8);
    List<Integer> redTagIds = Arrays.asList(9, 10, 11, 12, 13, 14, 15, 16);
    List<Integer> teamTagIds;
    @Override
    public void init() {
        Fly = new Flywheel();
        Fly.init(hardwareMap);
        Husky = hardwareMap.get(HuskyLens.class, "HuskyLens");
        Husky.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        bearing = new Husky();
        bearing.init(hardwareMap);
        secondaryIntake = hardwareMap.get(DcMotor.class, "Intook");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        Hood = hardwareMap.get(Servo.class,"Hood");
        ControlY = hardwareMap.get(Servo.class,"ControlY");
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
        StartTick = bearing.getCurrentPosition();
        StartHood = Hood.getPosition();
    }

    @Override
    public void loop() {

        updateShooter();
        UpdateToggle();
        UpdateLights();

        teamTagIds = RedBlue ? blueTagIds : redTagIds;
        telemetry.addData("Tracking team", RedBlue ? "Blue" : "Red");
        tick = bearing.getCurrentPosition();


         leftLimit = StartTick + 500;
         rightLimit = StartTick - 500;
        if (autoTrack) {
            CamTrack();
            TurretX();
            TurretY();
        } else{
                trackedId = -1;
            targetConfirmed = false;
            centered = true;
        }
                tick = bearing.getCurrentPosition();
                ManualTurr();
                TurrReset();
                bearing.HuskySetMotorPower(turretPower);
                UpdateDriveTrain();
                TelemetryUpdate();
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
    private  void UpdateLights(){
        if (gamepad1.dpad_left) {
            prism.loadAnimationsFromArtboard(
                    GoBildaPrismDriver.Artboard.ARTBOARD_2);
        } else if (RedBlue) {
            prism.loadAnimationsFromArtboard(
                    GoBildaPrismDriver.Artboard.ARTBOARD_1);
        } else {
            prism.loadAnimationsFromArtboard(
                    GoBildaPrismDriver.Artboard.ARTBOARD_0);
        }
    }
    private void UpdateDriveTrain(){
        speedDivider = isFastSpeed ? 2.0 : 1.0;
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
        turretPower = 0;
        tick = bearing.getCurrentPosition();
        int LeftTick = StartTick + 500;
        int RightTick = StartTick - 500;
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
    private void TelemetryUpdate(){
        telemetry.addData("Turret home ticks", StartTick);
        telemetry.addData("Bearing ticks", tick);
        telemetry.addData("Status", "Running");
        telemetry.addData("Team Number:", "32582");
        telemetry.addData("Speed mode:", speedDivider);
        telemetry.addData("Center X", centered);
        telemetry.addData("Center Y", centeredY);
        telemetry.addData("Action", actionX);
        telemetry.addData("Action", actionY);
        telemetry.addData("Turret target RPM", trackingRPM);
        telemetry.addData("Turret actual RPM", bearing.HuskygetRPM());
        telemetry.update();
    }
    private void CamTrack(){target = null;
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
        }}
    private void TurretX(){
        CamTrack();
        tick = bearing.getCurrentPosition();
         trackingRPM = 0.0;
        if (target == null) {
            targetConfirmed = false;
            centered = true;
            actionX = "No target";
        } else {
            telemetry.addData("Target ID", target.id);
            telemetry.addData("Target X", target.x);
            if (!targetConfirmed || target.id != trackedId) {
                // Require the same ID on the next read before moving.
                trackedId = target.id;
                targetConfirmed = true;
                centered = true;
                actionX = "Confirming tag";
            } else {
                int errorX = CENTER_X - target.x;
                int distanceX = Math.abs(errorX);
                if (distanceX <= STOP_PIXELS) {
                    centered = true;
                } else if (distanceX >= RESUME_PIXELS) {
                    centered = false;
                }

                if (centered) {
                    actionX = "Centered";
                } else if ((errorX > 0 && tick >= leftLimit)
                        || (errorX < 0 && tick <= rightLimit)) {
                    actionX = "At travel limit";
                } else {
                    // Add speed only for the portion beyond the fine aiming zone.
                    double fineRPM = FINE_RPM_PER_PIXEL * Math.min(distanceX, FINE_AIM_PIXELS);
                    double catchupRPM = CATCHUP_RPM_PER_PIXEL * Math.max(0, distanceX - FINE_AIM_PIXELS);
                    double speed = Math.min(MAX_TRACKING_RPM, fineRPM + catchupRPM);
                    trackingRPM = Math.copySign(speed, errorX);
                    actionX = errorX > 0 ? "Turning left" : "Turning right";
                }
            }
        }
        bearing.setMotorRPM(trackingRPM);
    }
    private void TurretY(){
    CamTrack();
    double HoodAngle = Hood.getPosition();
    DownLimit = StartHood;
    UpLimit = StartHood + .5;
    ControlYRPM = 0.0;
    if (target == null) {
        targetConfirmed = false;
        centeredY = true;
        actionY = "No target";
    } else {
        telemetry.addData("Target Y", target.y);
        if (!targetConfirmed || target.id != trackedId) {
            // Require the same ID on the next read before moving.
            trackedId = target.id;
            targetConfirmed = true;
            centeredY = true;
            actionY = "Confirming tag";
        } else {
            int ErrorY = CENTER_Y - target.y;
            int DistanceY = Math.abs(ErrorY);
            if (DistanceY <= STOP_PIXELS) {
                centeredY = true;
            } else if (DistanceY >= RESUME_PIXELS) {
                centeredY = false;
            }
            if (centeredY) {
                actionY = "Centered";
            } else if ((ErrorY > 0 && HoodAngle >= DownLimit)
                    || (ErrorY < 0 && HoodAngle <= UpLimit)) {
                actionY = "At travel limit";
            } else {
                double fineRPM = FINE_RPM_PER_PIXEL * Math.min(DistanceY, FINE_AIM_PIXELS);
                double catchupRPM = CATCHUP_RPM_PER_PIXEL * Math.max(0, DistanceY - FINE_AIM_PIXELS);
                double speed = Math.min(MAX_TRACKING_RPM, fineRPM + catchupRPM);
                ControlYRPM = Math.copySign(speed, ErrorY);
                actionY = ErrorY > 0 ? "Turning left" : "Turning right";
            }
        }

    }
    ControlY.setPosition(ControlYRPM);
    Hood.setPosition(-ControlY.getPosition());
    }






}



