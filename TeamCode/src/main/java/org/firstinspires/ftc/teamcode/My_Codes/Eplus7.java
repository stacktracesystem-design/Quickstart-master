package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Everything+ V7
 * Preserves the V6 hardware names and primary controls while improving:
 * - Mecanum drive input shaping and normalization
 * - Precision drive mode
 * - Shooter velocity control using FTC encoder ticks/second
 * - Safer shooter stop behavior (no automatic full-power reverse pulse)
 * - Button edge detection for shooter velocity adjustment
 * - Servo conflict handling and output caching
 * - Telemetry rate limiting and safe shutdown
 */
@TeleOp(name = "Everything+V7", group = "Linear OpMode")
@SuppressWarnings({"FieldCanBeLocal", "SameParameterValue", "unused"})
public class Eplus7 extends LinearOpMode {

    // ---------------------------------------------------------
    // Hardware
    // ---------------------------------------------------------
    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    private DcMotor intake;
    private DcMotorEx shooter;

    private Servo leftServo;
    private Servo rightServo;
    private Servo windmillServo;

    // ---------------------------------------------------------
    // Timing
    // ---------------------------------------------------------
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    // ---------------------------------------------------------
    // Drivetrain tuning
    // ---------------------------------------------------------
    private static final double DRIVE_SPEED_SCALE = 1.00;
    private static final double PRECISION_SPEED_SCALE = 0.40;
    private static final double STICK_DEADBAND = 0.05;
    private static final double DRIVE_CACHE_EPSILON = 0.003;

    // ---------------------------------------------------------
    // Shooter tuning
    // IMPORTANT: DcMotorEx.setVelocity() uses encoder ticks/sec,
    // not motor RPM. These values are ticks per second.
    // Verify that the selected motor and encoder can reach them.
    // ---------------------------------------------------------
    private static final double START_VELOCITY_TICKS_PER_SEC = 1400.0;
    private static final double MIN_VELOCITY_TICKS_PER_SEC = 1000.0;
    private static final double MAX_VELOCITY_TICKS_PER_SEC = 6000.0;
    private static final double VELOCITY_STEP_TICKS_PER_SEC = 25.0;
    private static final double SHOOTER_TRIGGER_THRESHOLD = 0.05;
    private static final double SHOOTER_CACHE_EPSILON = 1.0;

    private double targetShooterVelocity = START_VELOCITY_TICKS_PER_SEC;
    private double lastShooterVelocityCommand = Double.NaN;
    private boolean shooterWasActive = false;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // ---------------------------------------------------------
    // Servo positions (preserved from V6)
    // ---------------------------------------------------------
    private static final double LEFT_NEUTRAL = 0.50;
    private static final double RIGHT_NEUTRAL = 0.50;
    private static final double WINDMILL_NEUTRAL = 0.50;

    private static final double LEFT_GUIDE_DOWN = 1.00;
    private static final double RIGHT_GUIDE_DOWN = 0.00;
    private static final double LEFT_GUIDE_UP = 0.00;
    private static final double RIGHT_GUIDE_UP = 1.00;

    private static final double WINDMILL_POSITION_A = 0.00;
    private static final double WINDMILL_POSITION_B = 1.00;

    private double lastLeftServo = Double.NaN;
    private double lastRightServo = Double.NaN;
    private double lastWindmillServo = Double.NaN;

    // ---------------------------------------------------------
    // Cached motor outputs
    // ---------------------------------------------------------
    private double lastLF = Double.NaN;
    private double lastRF = Double.NaN;
    private double lastLB = Double.NaN;
    private double lastRB = Double.NaN;
    private double lastIntakePower = Double.NaN;

    // Current control values for telemetry
    private double driveInput;
    private double strafeInput;
    private double turnInput;
    private double requestedIntakePower;
    private String shooterStatus = "OFF";

    @Override
    public void runOpMode() {
        try {
            initializeHardware();

            telemetry.addData("Status", "Ready to start");
            telemetry.addData("Shooter setpoint", "%.0f ticks/sec",
                    targetShooterVelocity);
            telemetry.addLine("Drive: left stick | Turn: right stick X");
            telemetry.addLine("Precision: press left stick button");
            telemetry.addLine("Intake: left trigger | Reverse intake: X");
            telemetry.addLine("Shooter: hold right trigger");
            telemetry.addLine("Guides: bumpers | Windmill: A/B");
            telemetry.update();

            waitForStart();
            runtime.reset();
            telemetryTimer.reset();

            while (opModeIsActive()) {
                // 1. Read and shape driver inputs.
                driveInput = shapeAxis(-gamepad1.left_stick_y);
                strafeInput = shapeAxis(gamepad1.left_stick_x);
                turnInput = shapeAxis(gamepad1.right_stick_x);

                // 2. Precision mode scales all drivetrain axes.
                double speedScale = gamepad1.left_stick_button
                        ? PRECISION_SPEED_SCALE
                        : DRIVE_SPEED_SCALE;

                // 3. Mecanum wheel powers.
                double lfPower = driveInput + strafeInput + turnInput;
                double rfPower = driveInput - strafeInput - turnInput;
                double lbPower = driveInput - strafeInput + turnInput;
                double rbPower = driveInput + strafeInput - turnInput;

                // Normalize as a group so ratios are preserved.
                double maxWheelPower = Math.max(
                        Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                        Math.max(Math.abs(lbPower), Math.abs(rbPower)));

                if (maxWheelPower > 1.0) {
                    lfPower /= maxWheelPower;
                    rfPower /= maxWheelPower;
                    lbPower /= maxWheelPower;
                    rbPower /= maxWheelPower;
                }

                lfPower *= speedScale;
                rfPower *= speedScale;
                lbPower *= speedScale;
                rbPower *= speedScale;

                lastLF = setMotorPowerIfChanged(leftFrontDrive, lfPower, lastLF);
                lastRF = setMotorPowerIfChanged(rightFrontDrive, rfPower, lastRF);
                lastLB = setMotorPowerIfChanged(leftBackDrive, lbPower, lastLB);
                lastRB = setMotorPowerIfChanged(rightBackDrive, rbPower, lastRB);

                // 4. Adjust shooter velocity one step per D-pad press.
                if (gamepad1.dpad_up && !lastDpadUp) {
                    targetShooterVelocity = Math.min(
                            MAX_VELOCITY_TICKS_PER_SEC,
                            targetShooterVelocity + VELOCITY_STEP_TICKS_PER_SEC);
                }
                if (gamepad1.dpad_down && !lastDpadDown) {
                    targetShooterVelocity = Math.max(
                            MIN_VELOCITY_TICKS_PER_SEC,
                            targetShooterVelocity - VELOCITY_STEP_TICKS_PER_SEC);
                }
                lastDpadUp = gamepad1.dpad_up;
                lastDpadDown = gamepad1.dpad_down;

                // 5. Intake: left trigger pulls in; X reverses to clear a jam.
                requestedIntakePower = -gamepad1.left_trigger;
                if (gamepad1.x) {
                    requestedIntakePower = 1.0;
                }
                requestedIntakePower = Range.clip(
                        requestedIntakePower, -1.0, 1.0);
                lastIntakePower = setMotorPowerIfChanged(
                        intake, requestedIntakePower, lastIntakePower);

                // 6. Shooter: use encoder velocity control consistently.
                updateShooter(gamepad1.right_trigger);

                // 7. Flower guides.
                // Both bumpers together command neutral rather than
                // arbitrarily giving one bumper priority.
                double targetLeftServo;
                double targetRightServo;

                if (gamepad1.right_bumper && !gamepad1.left_bumper) {
                    targetLeftServo = LEFT_GUIDE_DOWN;
                    targetRightServo = RIGHT_GUIDE_DOWN;
                } else if (gamepad1.left_bumper && !gamepad1.right_bumper) {
                    targetLeftServo = LEFT_GUIDE_UP;
                    targetRightServo = RIGHT_GUIDE_UP;
                } else {
                    targetLeftServo = LEFT_NEUTRAL;
                    targetRightServo = RIGHT_NEUTRAL;
                }

                lastLeftServo = setServoIfChanged(
                        leftServo, targetLeftServo, lastLeftServo);
                lastRightServo = setServoIfChanged(
                        rightServo, targetRightServo, lastRightServo);

                // 8. Windmill feeder. A and B together command neutral.
                double targetWindmillServo;
                if (gamepad1.a && !gamepad1.b) {
                    targetWindmillServo = WINDMILL_POSITION_A;
                } else if (gamepad1.b && !gamepad1.a) {
                    targetWindmillServo = WINDMILL_POSITION_B;
                } else {
                    targetWindmillServo = WINDMILL_NEUTRAL;
                }

                lastWindmillServo = setServoIfChanged(
                        windmillServo, targetWindmillServo, lastWindmillServo);

                // 9. Rate-limited telemetry.
                if (telemetryTimer.seconds() >= 0.10) {
                    updateTelemetry(speedScale);
                    telemetryTimer.reset();
                }

                idle();
            }
        } finally {
            stopAllSafely();
        }
    }

    // ---------------------------------------------------------
    // Hardware initialization
    // ---------------------------------------------------------
    private void initializeHardware() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");
        windmillServo = hardwareMap.get(Servo.class, "servo_3");

        // Preserve the motor directions from the supplied V6.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        // Explicit modes make the control strategy predictable.
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Let the flywheel coast when released instead of applying
        // a sudden reverse command.
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        leftServo.setPosition(LEFT_NEUTRAL);
        rightServo.setPosition(RIGHT_NEUTRAL);
        windmillServo.setPosition(WINDMILL_NEUTRAL);

        lastLeftServo = LEFT_NEUTRAL;
        lastRightServo = RIGHT_NEUTRAL;
        lastWindmillServo = WINDMILL_NEUTRAL;
    }

    // ---------------------------------------------------------
    // Shooter velocity controller
    // ---------------------------------------------------------
    private void updateShooter(double triggerValue) {
        boolean shooterRequested = triggerValue > SHOOTER_TRIGGER_THRESHOLD;

        if (shooterRequested) {
            // setVelocity() and getVelocity() are in encoder ticks/sec.
            // Only send a new command when starting or changing setpoint.
            if (!shooterWasActive
                    || Double.isNaN(lastShooterVelocityCommand)
                    || Math.abs(targetShooterVelocity
                    - lastShooterVelocityCommand) >= SHOOTER_CACHE_EPSILON) {
                shooter.setVelocity(targetShooterVelocity);
                lastShooterVelocityCommand = targetShooterVelocity;
            }

            shooterWasActive = true;
            shooterStatus = "RUNNING";
        } else {
            if (shooterWasActive) {
                // Zero power allows the flywheel to coast (FLOAT).
                // No full-power reverse braking pulse is applied.
                shooter.setPower(0.0);
            }

            shooterWasActive = false;
            lastShooterVelocityCommand = Double.NaN;
            shooterStatus = "OFF / COASTING";
        }
    }

    // ---------------------------------------------------------
    // Input shaping
    // ---------------------------------------------------------
    private double shapeAxis(double rawInput) {
        double input = Range.clip(rawInput, -1.0, 1.0);

        if (Math.abs(input) <= STICK_DEADBAND) {
            return 0.0;
        }

        double magnitude = (Math.abs(input) - STICK_DEADBAND)
                / (1.0 - STICK_DEADBAND);
        double shapedMagnitude = 0.65 * magnitude
                + 0.35 * magnitude * magnitude * magnitude;

        return Math.copySign(shapedMagnitude, input);
    }

    // ---------------------------------------------------------
    // Motor output caching
    // ---------------------------------------------------------
    private double setMotorPowerIfChanged(
            DcMotor motor, double requestedPower, double previousPower) {

        double power = Range.clip(requestedPower, -1.0, 1.0);
        if (Math.abs(power) < 0.01) {
            power = 0.0;
        }

        boolean mustWriteZero = (power == 0.0 && previousPower != 0.0);
        boolean firstWrite = Double.isNaN(previousPower);
        boolean changedEnough = !firstWrite
                && Math.abs(power - previousPower) >= DRIVE_CACHE_EPSILON;

        if (firstWrite || mustWriteZero || changedEnough) {
            motor.setPower(power);
            return power;
        }

        return previousPower;
    }

    // ---------------------------------------------------------
    // Servo output caching
    // ---------------------------------------------------------
    private double setServoIfChanged(
            Servo servo, double requestedPosition, double previousPosition) {

        double position = Range.clip(requestedPosition, 0.0, 1.0);

        if (Double.isNaN(previousPosition)
                || Math.abs(position - previousPosition) > 0.001) {
            servo.setPosition(position);
            return position;
        }

        return previousPosition;
    }

    // ---------------------------------------------------------
    // Telemetry
    // ---------------------------------------------------------
    private void updateTelemetry(double speedScale) {
        double measuredVelocity = shooter.getVelocity();
        double velocityError = shooterWasActive
                ? targetShooterVelocity - measuredVelocity
                : 0.0;

        telemetry.addData("Runtime", "%.1f s", runtime.seconds());
        telemetry.addData("Drive Mode", speedScale < 1.0
                ? "PRECISION" : "NORMAL");
        telemetry.addData("Drive Inputs D/S/T", "%.2f / %.2f / %.2f",
                driveInput, strafeInput, turnInput);

        telemetry.addData("Shooter", shooterStatus);
        telemetry.addData("Shooter Target", "%.0f ticks/sec",
                targetShooterVelocity);
        telemetry.addData("Shooter Actual", "%.0f ticks/sec",
                measuredVelocity);
        telemetry.addData("Shooter Error", "%.0f ticks/sec",
                velocityError);

        telemetry.addData("Intake Power", "%.2f", lastIntakePower);
        telemetry.addData("Windmill", "%.2f", lastWindmillServo);
        telemetry.addData("Left / Right Guide", "%.2f / %.2f",
                lastLeftServo, lastRightServo);

        telemetry.addData("Drive LF/RF", "%.2f / %.2f", lastLF, lastRF);
        telemetry.addData("Drive LB/RB", "%.2f / %.2f", lastLB, lastRB);

        telemetry.addLine("D-pad up/down: shooter speed +/- 25 ticks/sec");
        telemetry.addLine("X: reverse intake to clear jams");
        telemetry.update();
    }

    // ---------------------------------------------------------
    // Drive zero-power configuration
    // ---------------------------------------------------------
    private void setDriveZeroPowerBehavior(
            DcMotor.ZeroPowerBehavior behavior) {
        leftFrontDrive.setZeroPowerBehavior(behavior);
        rightFrontDrive.setZeroPowerBehavior(behavior);
        leftBackDrive.setZeroPowerBehavior(behavior);
        rightBackDrive.setZeroPowerBehavior(behavior);
    }

    // ---------------------------------------------------------
    // Safe shutdown
    // ---------------------------------------------------------
    private void stopAllSafely() {
        if (leftFrontDrive != null) leftFrontDrive.setPower(0.0);
        if (rightFrontDrive != null) rightFrontDrive.setPower(0.0);
        if (leftBackDrive != null) leftBackDrive.setPower(0.0);
        if (rightBackDrive != null) rightBackDrive.setPower(0.0);

        if (intake != null) intake.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);

        if (leftServo != null) leftServo.setPosition(LEFT_NEUTRAL);
        if (rightServo != null) rightServo.setPosition(RIGHT_NEUTRAL);
        if (windmillServo != null) windmillServo.setPosition(WINDMILL_NEUTRAL);
    }
}