package org.firstinspires.ftc.teamcode;




import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;




public class PIDF extends LinearOpMode {




    private DcMotorEx flywheelMotor;
    private double highVelocity = 1500;
    private double lowVelocity = 900;
    private double curTargetVelocity = highVelocity;
    private double F = 0;
    private double P = 0;
    private double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    private int stepIndex = 0;




    @Override
    public void runOpMode() throws InterruptedException {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "motor");
        flywheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorEx.Direction.REVERSE);




        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);




        telemetry.addLine("init complete");
        telemetry.update();
        waitForStart();




        while (opModeIsActive()) {
            // Toggle target velocity
            if (gamepad1.y) {
                if (curTargetVelocity == highVelocity) curTargetVelocity = lowVelocity;
                else curTargetVelocity = highVelocity;
            }




            // Cycle through step sizes
            if (gamepad1.b) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }




            // Adjust F (Left/Right)
            if (gamepad1.dpad_left) F -= stepSizes[stepIndex];
            if (gamepad1.dpad_right) F += stepSizes[stepIndex];




            // Adjust P (Up/Down)
            if (gamepad1.dpad_up) P += stepSizes[stepIndex];
            if (gamepad1.dpad_down) P -= stepSizes[stepIndex];




            // Apply coefficients
            pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
            flywheelMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            flywheelMotor.setVelocity(curTargetVelocity);




            // Telemetry
            telemetry.addData("Target", curTargetVelocity);
            telemetry.addData("Velocity", flywheelMotor.getVelocity());
            telemetry.addData("Error", curTargetVelocity - flywheelMotor.getVelocity());
            telemetry.addData("P", P);
            telemetry.addData("F", F);
            telemetry.addData("Step", stepSizes[stepIndex]);
            telemetry.update();
        }
    }
}










