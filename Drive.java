package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
//husky will pilot the turret for teleop
import java.util.concurrent.TimeUnit;
import com.qualcomm.robotcore.util.ElapsedTime;
@TeleOp
public class Drive extends OpMode {
    boolean lastButtonState = false;
    boolean isFastSpeed = false;

    private HuskyLens huskyLens;
    private DcMotor fl, fr, bl, br;
    private double NewVolt;
    private double OldVolt;
    private VoltageSensor controlHubVoltageSensor;
    private ElapsedTime voltageTimer = new ElapsedTime();
    private double VoltageDifference = 0.0;
    private double BaseVolt;
    private double Life;

    //private Servo RIGHT, LEFT;
    @Override
    public void init() {

        huskyLens = hardwareMap.get(HuskyLens.class, "HuskyLens");
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");
        // RIGHT = hardwareMap.get(CRServo.class, "right side");
        // LEFT = hardwareMap.get(Servo.class, "left side");
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team Number:", "32582");
    }

    @Override
    public void start() {
        // Capture initial voltage right when the match starts and reset the timer
        OldVolt = controlHubVoltageSensor.getVoltage();
        voltageTimer.reset();

    }



    @Override
    public void loop() {
        double speedMultiplier;


        if (gamepad1.left_stick_button && !lastButtonState) {
            isFastSpeed = !isFastSpeed; // Switch the state (true to false, or false to true)
        }
        lastButtonState = gamepad1.left_stick_button; // Save the state for the next loop

// Set the speed based on the toggle state
        if (isFastSpeed) {
            speedMultiplier = 2;
        } else {
            speedMultiplier = 1;
        }


        double x = gamepad1.left_stick_x / speedMultiplier;
        double y = gamepad1.left_stick_y / speedMultiplier;
        double rx = gamepad1.right_stick_x / speedMultiplier;
        // RIGHT.setPower(gamepad1.right_trigger);
        //LEFT.setPosition(gamepad1.right_trigger);
        fl.setPower(x - (y - rx));
        fr.setPower(-x - (y + rx));
        bl.setPower(-x - (y - rx));
        br.setPower(x - (y + rx));
        telemetry.addData("Status", "Initialized");
        telemetry.addLine();
        telemetry.addData("Team Number:", "32582");
        telemetry.addLine();
        telemetry.addData("Speed", speedMultiplier);
        telemetry.addLine();
        HuskyLens.Block[] blocks = huskyLens.blocks();
        telemetry.addData("Block count", blocks.length);

        if (blocks.length > 0) {
            // Target the first detected block
            HuskyLens.Block target = blocks[0];
            int blockX = target.x;

            telemetry.addData("Block X", blockX);
            telemetry.addData("Block Y", target.y);

            // HuskyLens resolution is 320x240 pixels -> Center is X = 160


            if (blockX < (140)) {
                // Block is to the LEFT (X < 140) -> Turn Left

                fl.setPower(-.75);
                fr.setPower(.75);
                bl.setPower(-.75);
                br.setPower(.75);
                telemetry.addData("Action", "Turning Left");

            } else if (blockX > (180)) {
                // Block is to the RIGHT (X > 180) -> Turn Right

                fl.setPower(.75);
                fr.setPower(-.75);
                bl.setPower(.75);
                br.setPower(-.75);
                telemetry.addData("Action", "Turning Right");

            } else {
                // Block is in CENTER (140 <= X <= 180) -> Stop motors!
                fl.setPower(0);
                fr.setPower(0);
                bl.setPower(0);
                br.setPower(0);
                telemetry.addData("Action", "Centered - Motors Stopped");
            }
        } else {
            // No block detected -> Manual Gamepad Driving
            telemetry.addData("Action", "No block detected - Manual Drive");
            fl.setPower(x - (y - rx));
            fr.setPower(-x - (y + rx));
            bl.setPower(-x - (y - rx));
            br.setPower(x - (y + rx));
        }


        if (voltageTimer.milliseconds() >= 20000) {
            NewVolt = controlHubVoltageSensor.getVoltage();




            voltageTimer.reset();
        }
        telemetry.addLine();
        telemetry.addData("Status", "Running");
        telemetry.addData("Team Number:", "32582");
        telemetry.addData("Speed Factor", speedMultiplier);
        telemetry.addLine("--- VOLTAGE LOG (Updates every 30s) ---");
        telemetry.addData("Live Hub Voltage", controlHubVoltageSensor.getVoltage());
        telemetry.addData("Start Interval Volts (Old)", OldVolt);
        telemetry.addData("End Interval Volts (New)", NewVolt);
        double VoltageDifference = OldVolt - NewVolt;
        telemetry.addData("VOLTS USED IN WINDOW", VoltageDifference);
        telemetry.addData("Next calculation in", Math.max(0, (20000 - voltageTimer.milliseconds()) / 1000.0) + "s");
        BaseVolt = NewVolt - 11;
        Life = (BaseVolt/VoltageDifference) * 30;
        telemetry.addData("Estimated Time left:",Life );
    }


}




