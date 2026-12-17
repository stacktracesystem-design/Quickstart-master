package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "PIDF Tuning", group = "Linear OpMode")
@Disabled  // hidden: needs a motor named "motor", and the reversed shooter encoder breaks the built-in PID. Tune P live in TeleOpCode instead.
@SuppressWarnings({"unused", "FieldCanBeLocal"})
public class PIDF extends LinearOpMode {

    private final double highVelocity = 1500;
    private final double lowVelocity = 900;
    private double curTargetVelocity = highVelocity;
    private double F = 0;
    private double P = 0;
    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    private int stepIndex = 0;

    private boolean lastY = false;
    private boolean lastB = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx flywheelMotor = hardwareMap.get(DcMotorEx.class, "motor");
        flywheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorEx.Direction.REVERSE);

        flywheelMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        telemetry.addLine("init complete");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Toggle target velocity
            if (gamepad1.y && !lastY) {
                if (curTargetVelocity == highVelocity) curTargetVelocity = lowVelocity;
                else curTargetVelocity = highVelocity;
            }
            lastY = gamepad1.y;

            // Cycle through step sizes
            if (gamepad1.b && !lastB) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            lastB = gamepad1.b;

            // Adjust F (Left/Right)
            if (gamepad1.dpad_left && !lastDpadLeft) F -= stepSizes[stepIndex];
            lastDpadLeft = gamepad1.dpad_left;
            if (gamepad1.dpad_right && !lastDpadRight) F += stepSizes[stepIndex];
            lastDpadRight = gamepad1.dpad_right;

            // Adjust P (Up/Down)
            if (gamepad1.dpad_up && !lastDpadUp) P += stepSizes[stepIndex];
            lastDpadUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !lastDpadDown) P -= stepSizes[stepIndex];
            lastDpadDown = gamepad1.dpad_down;

            // Apply coefficients
            flywheelMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));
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











