package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Autonomous V6", group = "Linear OpMode")
@SuppressWarnings({"FieldCanBeLocal", "SameParameterValue", "unused"})
public class AutoCodeV6 extends LinearOpMode {

        // Hardware variables (Exact match to Eplus5 driving code)
        private DcMotor leftFrontDrive  = null;
        private DcMotor rightFrontDrive = null;
        private DcMotor leftBackDrive   = null;
        private DcMotor rightBackDrive  = null;

        private DcMotor intake  = null;
        private DcMotor shooter = null;

        private Servo leftServo      = null; // servo_1 (Passive Flower Left Guide)
        private Servo rightServo     = null; // servo_2 (Passive Flower Right Guide)
        private Servo windmill_servo = null; // servo_3 (Polycarbonate Windmill Feeder/Gate)

        // --- MOTOR & FIELD CONSTANTS (144"x144" field, 24"x24" tiles) ---
        static final double COUNTS_PER_INCH = 45.3;

        @Override
        public void runOpMode() throws InterruptedException {
            // 1. Hardware Mapping (Exact names from Eplus5)
            leftFrontDrive  = hardwareMap.get(DcMotor.class, "leftfront");
            rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
            leftBackDrive   = hardwareMap.get(DcMotor.class, "leftback");
            rightBackDrive  = hardwareMap.get(DcMotor.class, "rightback");

            intake  = hardwareMap.get(DcMotor.class, "intake");
            shooter = hardwareMap.get(DcMotor.class, "shooter");

            leftServo      = hardwareMap.get(Servo.class, "servo_1");
            rightServo     = hardwareMap.get(Servo.class, "servo_2");
            windmill_servo = hardwareMap.get(Servo.class, "servo_3");

            // 2. Motor Directions (Exact match to Eplus5)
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
            windmill_servo.setPosition(0.5);

            telemetry.addData("Status", "V20 Ready - Bee Start (Pure Encoder + Wall Touch)");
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

                // Feed pre-loads down custom sheet-metal ramp & active-brake
                windmill_servo.setPosition(0.0);
                sleep(2100);
                windmill_servo.setPosition(0.5);
                shooter.setPower(-1.0);
                sleep(200);
                shooter.setPower(0.0);

                // ================================================================
                // STEP 2: START INTAKE EARLY -> STRAFE TO CORNER GARDEN -> SHOOT
                // ================================================================
                intake.setPower(-1.0);

                sleep(100);
                encoderDrive(0.90, -80, 80, 80, -80);

                // Gentle 0.55 drive into corner Garden so Gecko rollers pull Pollen in
                encoderDrive(0.55, 10, 10, 10, 10);
                sleep(450);

                // Back out of Garden & stop intake
                encoderDrive(0.80, -10, -10, -10, -10);
                intake.setPower(0.0);

                // Start shooter spin-up BEFORE strafing back
                shooter.setPower(1.0);
                sleep(210);
                shooter.setPower(0.50);

                sleep(100);
                encoderDrive(0.90, 80, -80, -80, 80);
                encoderDrive(0.55, -8, -8, -8, -8); // Touch flat rear U-channel to wall

                // Feed Garden Pollen down metal chute & active-brake
                windmill_servo.setPosition(0.0);
                sleep(2300);
                windmill_servo.setPosition(0.5);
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

                // Start intake & LOWER passive flower arms before contact
                intake.setPower(-1.0);
                leftServo.setPosition(1.0);
                rightServo.setPosition(0.0);
                sleep(450);
                leftServo.setPosition(0.5);
                rightServo.setPosition(0.5);

                // Drive onto Flower
                encoderDrive(0.75, 30, 30, 30, 30);
                sleep(250);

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

                // Feed Flower Pollen down metal chute & active-brake
                windmill_servo.setPosition(0.0);
                sleep(2300);
                windmill_servo.setPosition(0.5);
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