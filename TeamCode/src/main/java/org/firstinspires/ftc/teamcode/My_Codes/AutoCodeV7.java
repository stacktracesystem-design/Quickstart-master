package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Autonomous(name = "Autonomous V7 Enhanced", group = "Linear OpMode")
@SuppressWarnings({"FieldCanBeLocal", "SameParameterValue", "unused", "BooleanMethodIsAlwaysInverted"})
public class AutoCodeV7 extends LinearOpMode {

    // =========================================================
    // HARDWARE
    // =========================================================

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    private DcMotor intake;
    private DcMotor shooter;

    private Servo leftServo;
    private Servo rightServo;
    private Servo windmillServo;

    // =========================================================
    // CALIBRATION AND SAFETY SETTINGS
    // =========================================================

    // Preserved from AutoCodeV6. Measure actual travel before competition.
    private static final double COUNTS_PER_INCH = 45.3;

    // Start equal to COUNTS_PER_INCH, then calibrate independently if
    // commanded strafes do not travel the measured lateral distance.
    private static final double STRAFE_COUNTS_PER_INCH = 45.3;

    // Timeout model is deliberately generous. It is a safety limit,
    // not a prediction of actual travel speed.
    private static final double ESTIMATED_INCHES_PER_SECOND = 18.0;
    private static final double TIMEOUT_MULTIPLIER = 2.0;
    private static final double TIMEOUT_EXTRA_SECONDS = 1.5;
    private static final double MIN_MOVE_TIMEOUT_SECONDS = 3.0;
    private static final double MAX_MOVE_TIMEOUT_SECONDS = 12.0;

    // A busy wheel should make encoder progress. If it does not, abort
    // rather than holding power against a jammed drivetrain.
    private static final double STALL_TIMEOUT_SECONDS = 1.5;
    private static final double WALL_STALL_TIMEOUT_SECONDS = 0.75;
    private static final int PROGRESS_TICKS = 3;
    private static final int POSITION_TOLERANCE_TICKS = 12;

    // Wall approach is deliberately slower than normal travel.
    // Stall-based wall detection is only an estimate; a touch sensor
    // or distance sensor would be more reliable.
    private static final double WALL_APPROACH_POWER = 0.30;
    private static final double MIN_WALL_TRAVEL_INCHES = 0.50;

    // Shooter settings preserved from V6.
    private static final double SHOOTER_BOOST_POWER = 1.0;
    private static final long SHOOTER_BOOST_MS = 210;
    private static final double SHOOTER_HOLD_POWER = 0.50;
    private static final double SHOOTER_CLEAR_POWER = -1.0;
    private static final long SHOOTER_CLEAR_MS = 200;

    private static final double INTAKE_POWER = -1.0;

    // Servo positions preserved from V6. These are mechanism-specific,
    // not universal servo neutral positions.
    private static final double LEFT_NEUTRAL = 0.5;
    private static final double RIGHT_NEUTRAL = 0.5;
    private static final double LEFT_FLOWER_DOWN = 1.0;
    private static final double RIGHT_FLOWER_DOWN = 0.0;
    private static final double LEFT_FLOWER_UP = 0.0;
    private static final double RIGHT_FLOWER_UP = 1.0;

    private static final double WINDMILL_HOLD = 0.5;
    private static final double WINDMILL_FEED = 0.0;

    private final ElapsedTime autonomousTimer = new ElapsedTime();

    // =========================================================
    // MAIN AUTONOMOUS
    // =========================================================

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            initializeHardware();

            telemetry.addData("Status", "Autonomous V7 Ready");
            telemetry.addData("Counts per inch", "%.2f", COUNTS_PER_INCH);
            telemetry.addLine("Original route retained; improved drive safety");
            telemetry.update();

            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            autonomousTimer.reset();

            // =====================================================
            // STEP 1: PRELOAD SHOOTING
            // =====================================================
            reportStep("1/4 - Preload shooting");

            if (!spinUpShooter()) return;
            if (!encoderDrive(0.75, 6, 6, 6, 6, "Move to preload shooting position")) return;
            if (!pause(800)) return;
            if (!feedAndClear(2100)) return;

            // =====================================================
            // STEP 2: CORNER GARDEN
            // =====================================================
            reportStep("2/4 - Corner Garden pickup");

            intake.setPower(INTAKE_POWER);
            if (!pause(100)) return;

            if (!encoderDrive(0.90, -80, 80, 80, -80, "Strafe to Corner Garden")) return;
            if (!encoderDrive(0.55, 10, 10, 10, 10, "Enter Corner Garden")) return;
            if (!pause(450)) return;
            if (!encoderDrive(0.80, -10, -10, -10, -10, "Back out of Corner Garden")) return;

            intake.setPower(0.0);

            // Spin up while returning to the shooting wall.
            if (!spinUpShooter()) return;
            if (!pause(100)) return;

            if (!encoderDrive(0.90, 80, -80, -80, 80, "Strafe back to shooting side")) return;
            if (!wallApproach(-8, "Square against rear wall after Garden")) return;
            if (!feedAndClear(2300)) return;

            // =====================================================
            // STEP 3: PASSIVE FLOWER PICKUP
            // =====================================================
            reportStep("3/4 - Passive Flower pickup");

            if (!pause(100)) return;
            if (!encoderDrive(0.90, -76, 76, 76, -76, "Strafe toward Flower")) return;
            if (!encoderDrive(0.85, 24, 24, 24, 24, "Clear Garden area")) return;

            intake.setPower(INTAKE_POWER);

            // Lower the guides and KEEP them lowered through the
            // forward pickup and 14-inch strip-back.
            leftServo.setPosition(LEFT_FLOWER_DOWN);
            rightServo.setPosition(RIGHT_FLOWER_DOWN);
            if (!pause(450)) return;

            if (!encoderDrive(0.75, 30, 30, 30, 30, "Drive onto Flower")) return;
            if (!pause(250)) return;
            if (!encoderDrive(0.75, -14, -14, -14, -14, "Strip pollen from Flower")) return;
            if (!pause(250)) return;

            // Lift only after the strip-back is complete.
            leftServo.setPosition(LEFT_FLOWER_UP);
            rightServo.setPosition(RIGHT_FLOWER_UP);
            if (!pause(450)) return;

            leftServo.setPosition(LEFT_NEUTRAL);
            rightServo.setPosition(RIGHT_NEUTRAL);

            if (!encoderDrive(0.90, -40, -40, -40, -40, "Return to rear wall")) return;
            intake.setPower(0.0);

            if (!spinUpShooter()) return;
            if (!pause(100)) return;

            if (!encoderDrive(0.90, 76, -76, -76, 76, "Strafe to shooting position")) return;
            if (!wallApproach(-5, "Square against rear wall after Flower")) return;
            if (!feedAndClear(2300)) return;

            // =====================================================
            // STEP 4: PARK
            // =====================================================
            reportStep("4/4 - Park in Blue Square");

            if (!pause(100)) return;
            if (!encoderDrive(0.90, -76, 76, 76, -76, "Strafe toward parking lane")) return;
            if (!encoderDrive(0.95, 72, 72, 72, 72, "Drive into parking square")) return;

            reportStep("AUTONOMOUS COMPLETE");
            telemetry.addData("Total time", "%.2f seconds", autonomousTimer.seconds());
            telemetry.update();

        } finally {
            stopAll();
        }
    }

    // =========================================================
    // INITIALIZATION
    // =========================================================

    private void initializeHardware() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");
        windmillServo = hardwareMap.get(Servo.class, "servo_3");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setPower(0.0);
        shooter.setPower(0.0);

        leftServo.setPosition(LEFT_NEUTRAL);
        rightServo.setPosition(RIGHT_NEUTRAL);
        windmillServo.setPosition(WINDMILL_HOLD);
    }

    // =========================================================
    // ENCODER DRIVE
    // Argument order is consistently LF, RF, LB, RB.
    // =========================================================

    private boolean encoderDrive(
            double speed,
            double lfInches,
            double rfInches,
            double lbInches,
            double rbInches,
            String moveName) {

        return encoderDrive(speed, lfInches, rfInches, lbInches, rbInches,
                moveName, false);
    }

    private boolean encoderDrive(
            double speed,
            double lfInches,
            double rfInches,
            double lbInches,
            double rbInches,
            String moveName,
            boolean expectWallContact) {

        if (!opModeIsActive()) return false;

        double power = Range.clip(Math.abs(speed), 0.05, 1.0);

        DcMotor[] motors = {
                leftFrontDrive, rightFrontDrive,
                leftBackDrive, rightBackDrive
        };

        double[] inches = {
                lfInches, rfInches, lbInches, rbInches
        };

        int[] targets = new int[4];
        int[] startPositions = new int[4];
        int[] lastPositions = new int[4];
        ElapsedTime[] progressTimers = new ElapsedTime[4];
        double maxDistance = 0.0;

        double countsPerInch = isPureStrafe(
                lfInches, rfInches, lbInches, rbInches)
                ? STRAFE_COUNTS_PER_INCH
                : COUNTS_PER_INCH;

        for (int i = 0; i < motors.length; i++) {
            startPositions[i] = motors[i].getCurrentPosition();
            lastPositions[i] = startPositions[i];
            targets[i] = startPositions[i]
                    + (int) Math.round(inches[i] * countsPerInch);
            motors[i].setTargetPosition(targets[i]);
            progressTimers[i] = new ElapsedTime();
            progressTimers[i].reset();
            maxDistance = Math.max(maxDistance, Math.abs(inches[i]));
        }

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);
        for (DcMotor motor : motors) {
            motor.setPower(power);
        }

        double calculatedTimeout =
                (maxDistance / (ESTIMATED_INCHES_PER_SECOND * power))
                        * TIMEOUT_MULTIPLIER + TIMEOUT_EXTRA_SECONDS;
        double timeoutSeconds = Range.clip(
                calculatedTimeout,
                MIN_MOVE_TIMEOUT_SECONDS,
                MAX_MOVE_TIMEOUT_SECONDS);

        double stallLimit = expectWallContact
                ? WALL_STALL_TIMEOUT_SECONDS
                : STALL_TIMEOUT_SECONDS;

        ElapsedTime moveTimer = new ElapsedTime();
        ElapsedTime telemetryTimer = new ElapsedTime();
        moveTimer.reset();
        telemetryTimer.reset();

        boolean completed = false;
        boolean wallContactDetected = false;
        int stalledMotorIndex = -1;

        while (opModeIsActive() && moveTimer.seconds() < timeoutSeconds) {
            boolean anyMotorBusy = false;
            int stalledCount = 0;
            int firstStalledIndex = -1;
            double totalTravelInches = 0.0;

            for (int i = 0; i < motors.length; i++) {
                int current = motors[i].getCurrentPosition();
                totalTravelInches += Math.abs(current - startPositions[i])
                        / countsPerInch;

                if (!motors[i].isBusy()) {
                    continue;
                }

                anyMotorBusy = true;

                if (Math.abs(current - lastPositions[i]) >= PROGRESS_TICKS) {
                    lastPositions[i] = current;
                    progressTimers[i].reset();
                } else if (Math.abs(targets[i] - current) > POSITION_TOLERANCE_TICKS
                        && progressTimers[i].seconds() >= stallLimit) {
                    stalledCount++;
                    if (firstStalledIndex < 0) {
                        firstStalledIndex = i;
                    }
                }
            }

            if (!anyMotorBusy) {
                completed = true;
                break;
            }

            // A wall contact is inferred only when at least three wheels
            // stop making progress and the robot has already moved a little.
            // This is not a substitute for a physical touch sensor.
            if (expectWallContact && stalledCount >= 3
                    && (totalTravelInches / 4.0) >= MIN_WALL_TRAVEL_INCHES) {
                wallContactDetected = true;
                break;
            }

            // For ordinary moves, any wheel that stops progressing is a fault.
            if (!expectWallContact && stalledCount > 0) {
                stalledMotorIndex = firstStalledIndex;
                break;
            }

            // If a wall-approach move has only one or two stalled wheels,
            // allow the remaining wheels a little longer, then abort safely.
            if (expectWallContact && stalledCount > 0
                    && moveTimer.seconds() > stallLimit + 1.0) {
                stalledMotorIndex = firstStalledIndex;
                break;
            }

            if (telemetryTimer.seconds() >= 0.10) {
                telemetry.addData("Step", moveName);
                telemetry.addData("Auto time", "%.1f s", autonomousTimer.seconds());
                telemetry.addData("Move time", "%.1f / %.1f s",
                        moveTimer.seconds(), timeoutSeconds);
                telemetry.addData("LF", "%d / %d",
                        leftFrontDrive.getCurrentPosition(), targets[0]);
                telemetry.addData("RF", "%d / %d",
                        rightFrontDrive.getCurrentPosition(), targets[1]);
                telemetry.addData("LB", "%d / %d",
                        leftBackDrive.getCurrentPosition(), targets[2]);
                telemetry.addData("RB", "%d / %d",
                        rightBackDrive.getCurrentPosition(), targets[3]);
                telemetry.update();
                telemetryTimer.reset();
            }

            idle();
        }

        boolean timedOut = opModeIsActive()
                && !completed && !wallContactDetected
                && stalledMotorIndex < 0
                && moveTimer.seconds() >= timeoutSeconds;

        stopDrive();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (!opModeIsActive()) return false;

        if (wallContactDetected) {
            telemetry.addData("Wall approach", "Contact inferred - %s", moveName);
            telemetry.update();
            return true;
        }

        if (stalledMotorIndex >= 0 || timedOut || !completed) {
            String reason = timedOut ? "TIMEOUT" : "WHEEL STALL / INCOMPLETE MOVE";
            telemetry.addData("DRIVE FAULT", reason);
            telemetry.addData("Move", moveName);
            if (stalledMotorIndex >= 0) {
                telemetry.addData("Wheel", wheelName(stalledMotorIndex));
            }
            telemetry.addData("Elapsed", "%.2f s", moveTimer.seconds());
            telemetry.update();
            return false;
        }

        return true;
    }

    // =========================================================
    // MOVEMENT CLASSIFICATION / STRAFE CALIBRATION
    // =========================================================

    private boolean isPureStrafe(
            double lf, double rf, double lb, double rb) {

        if (lf == 0 || rf == 0 || lb == 0 || rb == 0) {
            return false;
        }

        // Pure mecanum strafe: LF/RB share a sign, RF/LB share
        // the opposite sign.
        return Math.signum(lf) == Math.signum(rb)
                && Math.signum(rf) == Math.signum(lb)
                && Math.signum(lf) != Math.signum(rf);
    }

    // =========================================================
    // LOW-SPEED WALL APPROACH
    // =========================================================

    private boolean wallApproach(double inches, String moveName) {
        return encoderDrive(
                WALL_APPROACH_POWER,
                inches, inches, inches, inches,
                moveName,
                true);
    }

    private String wheelName(int index) {
        switch (index) {
            case 0: return "LF";
            case 1: return "RF";
            case 2: return "LB";
            case 3: return "RB";
            default: return "Unknown";
        }
    }

    // =========================================================
    // SHOOTER AND FEEDER
    // =========================================================

    private boolean spinUpShooter() {
        if (!opModeIsActive()) return false;

        shooter.setPower(SHOOTER_BOOST_POWER);
        if (!pause(SHOOTER_BOOST_MS)) return false;

        shooter.setPower(SHOOTER_HOLD_POWER);
        return opModeIsActive();
    }

    private boolean feedAndClear(long feedMilliseconds) {
        if (!opModeIsActive()) return false;

        windmillServo.setPosition(WINDMILL_FEED);
        if (!pause(feedMilliseconds)) return false;

        windmillServo.setPosition(WINDMILL_HOLD);
        shooter.setPower(SHOOTER_CLEAR_POWER);
        if (!pause(SHOOTER_CLEAR_MS)) return false;

        shooter.setPower(0.0);
        return opModeIsActive();
    }

    // =========================================================
    // PAUSE THAT STOPS PROMPTLY WHEN OP MODE IS STOPPED
    // =========================================================

    private boolean pause(long milliseconds) {
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        while (opModeIsActive() && timer.milliseconds() < milliseconds) {
            idle();
        }

        return opModeIsActive();
    }

    // =========================================================
    // STATUS / DRIVE HELPERS
    // =========================================================

    private void reportStep(String step) {
        telemetry.addData("Autonomous step", step);
        telemetry.addData("Elapsed", "%.2f s", autonomousTimer.seconds());
        telemetry.update();
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }

    private void setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        leftFrontDrive.setZeroPowerBehavior(behavior);
        rightFrontDrive.setZeroPowerBehavior(behavior);
        leftBackDrive.setZeroPowerBehavior(behavior);
        rightBackDrive.setZeroPowerBehavior(behavior);
    }

    private void stopDrive() {
        if (leftFrontDrive != null) leftFrontDrive.setPower(0.0);
        if (rightFrontDrive != null) rightFrontDrive.setPower(0.0);
        if (leftBackDrive != null) leftBackDrive.setPower(0.0);
        if (rightBackDrive != null) rightBackDrive.setPower(0.0);
    }

    // =========================================================
    // FINAL SHUTDOWN
    // =========================================================

    private void stopAll() {
        stopDrive();

        if (intake != null) intake.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);

        if (windmillServo != null) windmillServo.setPosition(WINDMILL_HOLD);
        if (leftServo != null) leftServo.setPosition(LEFT_NEUTRAL);
        if (rightServo != null) rightServo.setPosition(RIGHT_NEUTRAL);

        if (leftFrontDrive != null && rightFrontDrive != null
                && leftBackDrive != null && rightBackDrive != null) {
            setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}