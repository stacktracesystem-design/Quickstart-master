package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Autonomous V6", group = "Linear OpMode")
@SuppressWarnings({"FieldCanBeLocal", "SameParameterValue", "unused"})
public class AutoCodeV6 extends LinearOpMode {

    // Hardware variables (Exact match to TeleOpV6 + HLV3 HuskyLens config)
    private HuskyLens huskyLens;
    private DcMotor leftFrontDrive  = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive   = null;
    private DcMotor rightBackDrive  = null;

    private DcMotor intake  = null;
    private DcMotor shooter = null;

    private Servo leftServo      = null; // servo_1 (Passive Flower Left Guide)
    private Servo rightServo     = null; // servo_2 (Passive Flower Right Guide)
    private Servo windmillServo  = null; // servo_3 (Polycarbonate Windmill Feeder/Gate)

    // --- MOTOR & FIELD CONSTANTS (144"x144" field, 24"x24" tiles) ---
    static final double COUNTS_PER_INCH = 45.3;

    // --- HUSKYLENS CONSTANTS (Tuned for Centered Intake Hood Mount) ---
    static final double DRIVE_GAIN  = 0.005;
    static final double STRAFE_GAIN = 0.006;
    static final double TURN_GAIN   = 0.004;
    static final int TARGET_X = 160;               // Exact horizontal center (320px width)
    static final int TARGET_Y = 175;               // Higher Y = closer to Gecko rollers from hood height
    static final double CAMERA_ANGLE_OFFSET = 0.0; // Centered forward hood mount

    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Hardware Mapping (Exact names from TeleOpV6 + "huskyLens" from HLV3)
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "rightback");

        intake  = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");

        leftServo      = hardwareMap.get(Servo.class, "servo_1");
        rightServo     = hardwareMap.get(Servo.class, "servo_2");
        windmillServo  = hardwareMap.get(Servo.class, "servo_3");

        huskyLens = hardwareMap.get(HuskyLens.class, "huskyLens");
        // Same mode as HLV3; otherwise the camera keeps whatever mode it was last left in
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        // 2. Motor Directions (Exact match to TeleOpV6)
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 0.5 = no movement (Windmill blocks balls from rolling into flywheel while driving)
        leftServo.setPosition(0.5);
        rightServo.setPosition(0.5);
        windmillServo.setPosition(0.5);

        telemetry.addData("Status", "V18 Ready - Bee Start (Hood HuskyLens)");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // ================================================================
            // STEP 1: SPIN UP EARLY -> MOVE FORWARD NEAR WALL -> SHOOT PRE-LOADS
            // ================================================================
            shooter.setPower(1.0);
            sleep(210);
            shooter.setPower(0.50);

            encoderDrive(0.75, 6, 6, 6, 6);
            sleep(800); // Extra flywheel spin-up buffer before feeding

            windmillServo.setPosition(0.0);
            sleep(1800);
            windmillServo.setPosition(0.5);
            shooter.setPower(-1.0);
            sleep(200);
            shooter.setPower(0.0);

            // ================================================================
            // STEP 2: START INTAKE EARLY -> STRAFE TO CORNER GARDEN -> SHOOT
            // ================================================================
            // Start Gecko wheel intake before strafing into corner Garden
            intake.setPower(-1.0);

            sleep(100);
            encoderDrive(0.90, -80, 80, 80, -80);

            // Drive into corner Garden so 72mm outer Gecko wheels pull Pollen in
            encoderDrive(0.65, 8, 8, 8, 8);
            trackBallUntilClose(1.0);
            sleep(350);

            // Back out of Garden & stop intake
            encoderDrive(0.80, -8, -8, -8, -8);
            intake.setPower(0.0);

            // Start shooter spin-up BEFORE strafing back (windmill at 0.5 holds balls in hopper)
            shooter.setPower(1.0);
            sleep(210);
            shooter.setPower(0.50);

            sleep(100);
            encoderDrive(0.90, 80, -80, -80, 80);
            encoderDrive(0.55, -8, -8, -8, -8); // Touch back wall

            // Feed Garden Pollen & active-brake
            windmillServo.setPosition(0.0);
            sleep(2200);
            windmillServo.setPosition(0.5);
            shooter.setPower(-1.0);
            sleep(200);
            shooter.setPower(0.0);

            // ================================================================
            // STEP 3: PASSIVE FLOWER INTAKE (LOWER -> STRIP BACK -> LIFT -> SHOOT)
            // ================================================================
            sleep(100);
            encoderDrive(0.90, -76, 76, 76, -76);

            // Clear corner Garden first before lowering passive flower guides
            encoderDrive(0.85, 24, 24, 24, 24);

            // Start Gecko intake & LOWER passive flower arms before contact
            intake.setPower(-1.0);
            leftServo.setPosition(1.0);
            rightServo.setPosition(0.0);
            sleep(450);
            leftServo.setPosition(0.5);
            rightServo.setPosition(0.5);

            // Drive remaining 24" onto Flower & align with HuskyLens
            encoderDrive(0.80, 24, 24, 24, 24);
            encoderDrive(0.60, 6, 6, 6, 6);
            trackBallUntilClose(0.8);

            // Back up 14" WITH ARMS STILL LOWERED to passively strip Pollen into intake
            encoderDrive(0.75, -14, -14, -14, -14);
            sleep(250);

            // LIFT passive flower arms back up once clear of Flower, then stop (0.5)
            leftServo.setPosition(0.0);
            rightServo.setPosition(1.0);
            sleep(450);
            leftServo.setPosition(0.5);
            rightServo.setPosition(0.5);

            // Back up remaining 40" to rear wall & stop intake
            encoderDrive(0.90, -40, -40, -40, -40);
            intake.setPower(0.0);

            // Start shooter spin-up BEFORE strafing back to the shooting wall
            shooter.setPower(1.0);
            sleep(210);
            shooter.setPower(0.50);

            sleep(100);
            encoderDrive(0.90, 76, -76, -76, 76);
            encoderDrive(0.55, -5, -5, -5, -5); // Touch back wall

            // Feed Flower Pollen & active-brake
            windmillServo.setPosition(0.0);
            sleep(2000);
            windmillServo.setPosition(0.5);
            shooter.setPower(-1.0);
            sleep(200);
            shooter.setPower(0.0);

            // ================================================================
            // STEP 4: PARK IN BLUE SQUARE (LEFT WALL)
            // ================================================================
            sleep(100);
            encoderDrive(0.90, -76, 76, 76, -76);
            encoderDrive(0.95, 72, 72, 72, 72);
        }
    }

    /**
     * Updated from HLF V2: Uses Mecanum strafing + drive to center and approach Pollen
     * without losing your wall-square heading, capped at 0.35 speed.
     */
    public void trackBallUntilClose(double timeoutSeconds) {
        ElapsedTime runtime = new ElapsedTime();
        runtime.reset();

        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        while (opModeIsActive() && (runtime.seconds() < timeoutSeconds)) {
            double drive  = 0;
            double strafe = 0;
            double turn   = 0;

            HuskyLens.Block[] blocks = huskyLens.blocks();

            if (blocks.length > 0) {
                HuskyLens.Block targetBlock = blocks[0];

                int errorX = targetBlock.x - TARGET_X;
                int errorY = targetBlock.y - TARGET_Y;

                if (Math.abs(errorY) < 15) {
                    telemetry.addData("Target", "Reached close distance! Advancing step.");
                    break;
                }

                strafe = errorX * STRAFE_GAIN;
                turn   = CAMERA_ANGLE_OFFSET * TURN_GAIN;
                drive  = -errorY * DRIVE_GAIN;

                telemetry.addData("Target", "Tracking Object");
                telemetry.addData("Center X/Y", "%d, %d", targetBlock.x, targetBlock.y);
            } else {
                telemetry.addData("Target", "Searching...");
            }

            double leftFrontPower  = drive + strafe + turn;
            double rightFrontPower = drive - strafe - turn;
            double leftBackPower   = drive - strafe + turn;
            double rightBackPower  = drive + strafe - turn;

            double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > 0.35) {
                leftFrontPower /= (max / 0.35);
                rightFrontPower /= (max / 0.35);
                leftBackPower /= (max / 0.35);
                rightBackPower /= (max / 0.35);
            }

            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);

            telemetry.addData("Motor Powers", "LF:%.2f RF:%.2f LB:%.2f RB:%.2f",
                    leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
            telemetry.update();
        }

        setDrivePower(0);
    }

    /**
     * Drives precise distance steps using built-in motor rotation targets.
     * Wheel order: (speed, lfInches, lbInches, rfInches, rbInches)
     */

    public void encoderDrive(double speed, double lfInches, double lbInches, double rfInches, double rbInches) {
        int newLfTarget, newLbTarget, newRfTarget, newRbTarget;

        if (opModeIsActive()) {
            newLfTarget = leftFrontDrive.getCurrentPosition() + (int)(lfInches * COUNTS_PER_INCH);
            newLbTarget = leftBackDrive.getCurrentPosition() + (int)(lbInches * COUNTS_PER_INCH);
            newRfTarget = rightFrontDrive.getCurrentPosition() + (int)(rfInches * COUNTS_PER_INCH);
            newRbTarget = rightBackDrive.getCurrentPosition() + (int)(rbInches * COUNTS_PER_INCH);

            leftFrontDrive.setTargetPosition(newLfTarget);
            leftBackDrive.setTargetPosition(newLbTarget);
            rightFrontDrive.setTargetPosition(newRfTarget);
            rightBackDrive.setTargetPosition(newRbTarget);
            setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

            leftFrontDrive.setPower(Math.abs(speed));
            leftBackDrive.setPower(Math.abs(speed));
            rightFrontDrive.setPower(Math.abs(speed));
            rightBackDrive.setPower(Math.abs(speed));

            ElapsedTime moveTimer = new ElapsedTime();

            while (opModeIsActive() &&
                    moveTimer.seconds() < 3.0 &&
                    (leftFrontDrive.isBusy() && leftBackDrive.isBusy() && rightFrontDrive.isBusy() && rightBackDrive.isBusy())) {
                telemetry.addData("Encoder Move", "LF Pos: %d -> Target: %d", leftFrontDrive.getCurrentPosition(), newLfTarget);
                telemetry.update();
            }

            setDrivePower(0);
            setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }

    private void setDrivePower(double power) {
        leftFrontDrive.setPower(power);
        leftBackDrive.setPower(power);
        rightFrontDrive.setPower(power);
        rightBackDrive.setPower(power);
    }
}