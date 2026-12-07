package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "coach_single_DC", group = "Linear Opmode")
public class huskyLen extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();


    private HuskyLens huskyLens;
    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    @Override
    public void runOpMode() {


        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");


        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);


        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.OBJECT_TRACKING);


        telemetry.addData("Status", "Initialized & Mode Set");
        telemetry.addData("Controls", "Hold A to Stop | Hold B to Auto-Track Ball");
        telemetry.update();


        waitForStart();
        if (isStopRequested()) return;
        runtime.reset();


        while (opModeIsActive()) {


            if (gamepad1.a) {
                leftFrontDrive.setPower(0);
                leftBackDrive.setPower(0);
                rightFrontDrive.setPower(0);
                rightBackDrive.setPower(0);

                telemetry.addData("Status", "STOPPED - A Button Held");
                telemetry.update();
                continue;
            }


            if (gamepad1.b) {
                HuskyLens.Block[] blocks = huskyLens.blocks();

                if (blocks.length > 0) {
                    HuskyLens.Block ball = blocks[0];
                    int errorX = ball.x - 160;


                    double Kp = 0.003;
                    double turnPower = errorX * Kp;
                    double forwardPower = 0.15;


                    if (ball.width > 140) {
                        forwardPower = 0;
                    }


                    leftFrontDrive.setPower(forwardPower + turnPower);
                    leftBackDrive.setPower(forwardPower + turnPower);
                    rightFrontDrive.setPower(forwardPower - turnPower);
                    rightBackDrive.setPower(forwardPower - turnPower);

                    telemetry.addData("Status", "AUTO-TRACKING BALL");
                    telemetry.addData("Ball Center X", ball.x);
                    telemetry.addData("Ball Width", ball.width);
                } else {

                    leftFrontDrive.setPower(0);
                    leftBackDrive.setPower(0);
                    rightFrontDrive.setPower(0);
                    rightBackDrive.setPower(0);
                    telemetry.addData("Status", "AUTO-TRACKING: Ball Lost!");
                }
                telemetry.update();
                continue;
            }




            if (gamepad1.left_stick_y < -0.5 && gamepad1.left_stick_x > 0.5) {
                leftFrontDrive.setPower(1.0);
                rightFrontDrive.setPower(0.0);
                leftBackDrive.setPower(0.0);
                rightBackDrive.setPower(1.0);
                telemetry.addData("Driving Mode", "Manual Diagonal Forward-Right");
            }
            else if (gamepad1.left_stick_y < -0.5 && gamepad1.left_stick_x < -0.5) {
                leftFrontDrive.setPower(0.0);
                rightFrontDrive.setPower(1.0);
                leftBackDrive.setPower(1.0);
                rightBackDrive.setPower(0.0);
                telemetry.addData("Driving Mode", "Manual Diagonal Forward-Left");
            }
            else if (gamepad1.left_stick_y > 0.5 && gamepad1.left_stick_x > 0.5) {
                leftFrontDrive.setPower(0.0);
                rightFrontDrive.setPower(-1.0);
                leftBackDrive.setPower(-1.0);
                rightBackDrive.setPower(0.0);
                telemetry.addData("Driving Mode", "Manual Diagonal Backward-Right");
            }
            else if (gamepad1.left_stick_y > 0.5 && gamepad1.left_stick_x < -0.5) {
                leftFrontDrive.setPower(-1.0);
                rightFrontDrive.setPower(0.0);
                leftBackDrive.setPower(0.0);
                rightBackDrive.setPower(-1.0);
                telemetry.addData("Driving Mode", "Manual Diagonal Backward-Left");
            }

            else {
                double y = -gamepad1.left_stick_y;
                double x = gamepad1.left_stick_x * 1.1;
                double rx = gamepad1.right_stick_x;

                double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

                double frontLeftPower  = (y + x + rx) / denominator;
                double backLeftPower   = (y - x + rx) / denominator;
                double frontRightPower = (y - x - rx) / denominator;
                double backRightPower  = (y + x - rx) / denominator;

                leftFrontDrive.setPower(frontLeftPower);
                leftBackDrive.setPower(backLeftPower);
                rightFrontDrive.setPower(frontRightPower);
                rightBackDrive.setPower(backRightPower);

                telemetry.addData("Driving Mode", "Standard Mecanum Control");
            }


            telemetry.addData("Status", "RUNNING");
            telemetry.addData("Runtime", runtime.toString());
            telemetry.update();
        }


        leftFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightFrontDrive.setPower(0);
        rightBackDrive.setPower(0);
    }
}
