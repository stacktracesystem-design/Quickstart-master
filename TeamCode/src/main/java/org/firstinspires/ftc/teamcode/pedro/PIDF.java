package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

/*
 * Shooter P + F tuning. Uses the SAME software speed control as TeleOpV6, BlueAuto and RedAuto,
 * so the numbers tuned here can be pasted straight into SHOOTER_P / SHOOTER_F in all three files.
 *
 *   power = (F * target + P * (target - measured)) / 32767
 *
 * Controls (gamepad1):
 *   Y (press)          - switch target speed between high and low
 *   B (press)          - cycle the step size
 *   D-pad right/left   - F + / - step
 *   D-pad up/down      - P + / - step
 *
 * How to tune:
 *   1. Set P to 0, then raise F until the measured speed is close to the target at BOTH speeds.
 *   2. Raise P until the speed recovers quickly after a shot, but stop before it starts to oscillate.
 */
@TeleOp(name = "PIDF Tuning", group = "Linear OpMode")
@SuppressWarnings({"unused", "FieldCanBeLocal"})
public class PIDF extends LinearOpMode {

    // Same as TeleOpV6: the shooter encoder counts opposite to motor power, so flip the reading
    private static final double SHOOTER_ENCODER_SIGN = -1.0; // set to +1 if the motor wires get fixed

    private final double highVelocity = 1500;   // ticks/sec
    private final double lowVelocity = 900;     // ticks/sec
    private double curTargetVelocity = highVelocity;

    // Start from the values currently in TeleOpV6 / the autos
    private double F = 12.6;
    private double P = 76.545;

    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    private int stepIndex = 1;                  // starts at 1.0

    private boolean lastY = false;
    private boolean lastB = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotor.Direction.REVERSE);               // same as TeleOpV6
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);          // encoder still reads; we do the control
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // same as TeleOpV6 while shooting

        telemetry.addLine("Shooter spins up as soon as you press START");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Switch target velocity
            if (gamepad1.y && !lastY) {
                curTargetVelocity = (curTargetVelocity == highVelocity) ? lowVelocity : highVelocity;
            }
            lastY = gamepad1.y;

            // Cycle through step sizes
            if (gamepad1.b && !lastB) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            lastB = gamepad1.b;

            // Adjust F (Left/Right)
            if (gamepad1.dpad_left && !lastDpadLeft) F = Math.max(0.0, F - stepSizes[stepIndex]);
            lastDpadLeft = gamepad1.dpad_left;
            if (gamepad1.dpad_right && !lastDpadRight) F += stepSizes[stepIndex];
            lastDpadRight = gamepad1.dpad_right;

            // Adjust P (Up/Down)
            if (gamepad1.dpad_up && !lastDpadUp) P += stepSizes[stepIndex];
            lastDpadUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !lastDpadDown) P = Math.max(0.0, P - stepSizes[stepIndex]);
            lastDpadDown = gamepad1.dpad_down;

            // Software P + F control (same formula as TeleOpV6)
            double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
            double power = (F * curTargetVelocity + P * (curTargetVelocity - measured)) / 32767.0;
            power = Range.clip(power, 0.0, 1.0);
            shooter.setPower(power);

            // Telemetry
            telemetry.addData("Target", "%.0f tps (Y to switch)", curTargetVelocity);
            telemetry.addData("Velocity", "%.0f tps", measured);
            telemetry.addData("Error", "%.0f tps", curTargetVelocity - measured);
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("P", "%.3f (D-pad up/down)", P);
            telemetry.addData("F", "%.3f (D-pad right/left)", F);
            telemetry.addData("Step", "%s (B to change)", stepSizes[stepIndex]);
            telemetry.update();
        }

        shooter.setPower(0);
    }
}
