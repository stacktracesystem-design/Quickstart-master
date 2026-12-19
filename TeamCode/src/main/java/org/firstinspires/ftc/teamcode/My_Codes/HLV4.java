package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Husky Lens V4 Enhanced", group = "Linear OpMode")
@SuppressWarnings({"FieldCanBeLocal", "SameParameterValue", "unused"})
public class HLV4 extends LinearOpMode {
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private DcMotor intake, shooter;
    private Servo leftServo, rightServo, windmillServo;
    private HuskyLens huskyLens;

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean shooterTriggerWasPressed = false;

    // Drive tuning
    private static final double DRIVE_SCALE = 1.0;
    private static final double STICK_DEADBAND = 0.06;
    private static final double STICK_EXPONENT = 1.6;

    // HuskyLens tuning: assumes 320 x 240 image.
    private static final int TARGET_X = 160;
    private static final int TARGET_Y = 215;
    private static final int X_DEADBAND = 10;
    private static final int Y_TOLERANCE = 8;
    private static final int TARGET_COLOR_ID = -1; // -1 = accept any trained color
    private static final int MIN_BLOCK_AREA = 150;
    private static final double STRAFE_KP = 0.0040;
    private static final double DRIVE_KP = 0.0055;
    private static final double MIN_STRAFE_POWER = 0.12;
    private static final double MAX_STRAFE_POWER = 0.32;
    private static final double MIN_APPROACH_POWER = 0.12;
    private static final double MAX_APPROACH_POWER = 0.35;

    // Shooter is open-loop power control (not RPM control).
    private static final double SHOOTER_BOOST_POWER = 1.0;
    private static final double SHOOTER_HOLD_POWER = 0.50;
    private static final double SHOOTER_BOOST_SECONDS = 0.21;
    private static final double TRIGGER_THRESHOLD = 0.05;

    // Servo positions
    private static final double LEFT_NEUTRAL = 0.5;
    private static final double RIGHT_NEUTRAL = 0.5;
    private static final double LEFT_DOWN = 1.0;
    private static final double RIGHT_DOWN = 0.0;
    private static final double LEFT_UP = 0.0;
    private static final double RIGHT_UP = 1.0;
    private static final double WINDMILL_NEUTRAL = 0.5;
    private static final double WINDMILL_A = 0.0;
    private static final double WINDMILL_Y = 1.0;

    private double lastLF = Double.NaN, lastRF = Double.NaN;
    private double lastLB = Double.NaN, lastRB = Double.NaN;
    private double lastIntake = Double.NaN, lastShooter = Double.NaN;
    private double lastLeftServo = Double.NaN, lastRightServo = Double.NaN;
    private double lastWindmillServo = Double.NaN;
    private int loopCounter = 0;

    @Override
    public void runOpMode() {
        try {
            initializeHardware();

            telemetry.addLine("HuskyLens V4 Enhanced");
            telemetry.addData("Status", "Ready");
            telemetry.addLine("Hold B: vision-assisted intake");
            telemetry.addLine("A/Y: windmill positions; bumpers: flower guides");
            telemetry.update();

            waitForStart();
            runtime.reset();

            while (opModeIsActive()) {
                loopCounter++;

                double drive = shapeStick(-gamepad1.left_stick_y);
                double strafe = shapeStick(gamepad1.left_stick_x);
                double turn = shapeStick(gamepad1.right_stick_x);
                double intakePower = -gamepad1.left_trigger;

                String visionStatus = "Manual";
                int targetX = -1, targetY = -1, targetArea = 0;

                if (gamepad1.b) {
                    intakePower = -1.0;
                    try {
                        HuskyLens.Block best = selectBestBlock(huskyLens.blocks());
                        if (best != null) {
                            targetX = best.x;
                            targetY = best.y;
                            targetArea = best.width * best.height;

                            int errorX = best.x - TARGET_X;
                            int errorY = TARGET_Y - best.y;

                            // Correct horizontal error with strafe only.
                            if (Math.abs(errorX) <= X_DEADBAND) {
                                strafe = 0.0;
                            } else {
                                strafe = minPower(errorX * STRAFE_KP,
                                        MIN_STRAFE_POWER, MAX_STRAFE_POWER);
                            }

                            // Approach only while the object is above
                            // the intake target row. Stop at the threshold.
                            if (errorY > Y_TOLERANCE) {
                                drive = minPower(errorY * DRIVE_KP,
                                        MIN_APPROACH_POWER, MAX_APPROACH_POWER);
                            } else {
                                drive = 0.0;
                            }

                            visionStatus = "LOCKED";
                        } else {
                            // No target: preserve manual stick control.
                            visionStatus = "SEARCHING - manual drive";
                        }
                    } catch (RuntimeException e) {
                        visionStatus = "HUSKYLENS READ ERROR";
                    }
                }

                double[] wheels = mecanum(drive, strafe, turn);
                setDrivePowers(wheels[0], wheels[1], wheels[2], wheels[3]);

                double shooterPower = getShooterPower(gamepad1.right_trigger);
                setIntakePower(intakePower);
                setShooterPower(shooterPower);

                double leftPos = LEFT_NEUTRAL;
                double rightPos = RIGHT_NEUTRAL;
                if (gamepad1.right_bumper) {
                    leftPos = LEFT_DOWN;
                    rightPos = RIGHT_DOWN;
                } else if (gamepad1.left_bumper) {
                    leftPos = LEFT_UP;
                    rightPos = RIGHT_UP;
                }
                setGuidePositions(leftPos, rightPos);

                double windmillPos = WINDMILL_NEUTRAL;
                if (gamepad1.a) {
                    windmillPos = WINDMILL_A;
                } else if (gamepad1.y) {
                    windmillPos = WINDMILL_Y;
                }
                setWindmillPosition(windmillPos);

                if (loopCounter % 5 == 0) {
                    telemetry.addData("Runtime", "%.1f s", runtime.seconds());
                    telemetry.addData("Vision", visionStatus);
                    telemetry.addData("Target X/Y", "%d / %d", targetX, targetY);
                    telemetry.addData("Target area", targetArea);
                    telemetry.addData("Drive D/S/T", "%.2f / %.2f / %.2f",
                            drive, strafe, turn);
                    telemetry.addData("Intake / Shooter", "%.2f / %.2f",
                            lastIntake, lastShooter);
                    telemetry.addData("Wheels LF/RF", "%.2f / %.2f", lastLF, lastRF);
                    telemetry.addData("Wheels LB/RB", "%.2f / %.2f", lastLB, lastRB);
                    telemetry.addData("Guides L/R", "%.2f / %.2f",
                            lastLeftServo, lastRightServo);
                    telemetry.addData("Windmill", "%.2f", lastWindmillServo);
                    telemetry.update();
                }
                idle();
            }
        } finally {
            stopAll();
        }
    }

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

        huskyLens = hardwareMap.get(HuskyLens.class, "huskyLens");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        setDrivePowers(0, 0, 0, 0);
        setIntakePower(0);
        setShooterPower(0);
        setGuidePositions(LEFT_NEUTRAL, RIGHT_NEUTRAL);
        setWindmillPosition(WINDMILL_NEUTRAL);
    }

    private double shapeStick(double value) {
        if (Math.abs(value) < STICK_DEADBAND) return 0.0;
        double scaled = (Math.abs(value) - STICK_DEADBAND) / (1.0 - STICK_DEADBAND);
        return Math.signum(value) * Math.pow(scaled, STICK_EXPONENT);
    }

    private double[] mecanum(double drive, double strafe, double turn) {
        double lf = drive + strafe + turn;
        double rf = drive - strafe - turn;
        double lb = drive - strafe + turn;
        double rb = drive + strafe - turn;
        double max = Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                Math.max(Math.abs(lb), Math.abs(rb)));
        if (max > 1.0) {
            lf /= max; rf /= max; lb /= max; rb /= max;
        }
        return new double[] {
                lf * DRIVE_SCALE, rf * DRIVE_SCALE,
                lb * DRIVE_SCALE, rb * DRIVE_SCALE
        };
    }

    private void setDrivePowers(double lf, double rf, double lb, double rb) {
        lf = Range.clip(lf, -1, 1);
        rf = Range.clip(rf, -1, 1);
        lb = Range.clip(lb, -1, 1);
        rb = Range.clip(rb, -1, 1);
        if (Double.isNaN(lastLF) || Math.abs(lf - lastLF) > 0.001) {
            leftFrontDrive.setPower(lf); lastLF = lf;
        }
        if (Double.isNaN(lastRF) || Math.abs(rf - lastRF) > 0.001) {
            rightFrontDrive.setPower(rf); lastRF = rf;
        }
        if (Double.isNaN(lastLB) || Math.abs(lb - lastLB) > 0.001) {
            leftBackDrive.setPower(lb); lastLB = lb;
        }
        if (Double.isNaN(lastRB) || Math.abs(rb - lastRB) > 0.001) {
            rightBackDrive.setPower(rb); lastRB = rb;
        }
    }

    private void setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        leftFrontDrive.setZeroPowerBehavior(behavior);
        rightFrontDrive.setZeroPowerBehavior(behavior);
        leftBackDrive.setZeroPowerBehavior(behavior);
        rightBackDrive.setZeroPowerBehavior(behavior);
    }

    private HuskyLens.Block selectBestBlock(HuskyLens.Block[] blocks) {
        if (blocks == null) return null;
        HuskyLens.Block best = null;
        double bestScore = Double.NEGATIVE_INFINITY;

        for (HuskyLens.Block block : blocks) {
            if (block == null) continue;
            int area = block.width * block.height;
            if (area < MIN_BLOCK_AREA) continue;
            if (TARGET_COLOR_ID >= 0 && block.id != TARGET_COLOR_ID) continue;

            double score = area - Math.abs(block.x - TARGET_X) * 0.5;
            if (score > bestScore) {
                bestScore = score;
                best = block;
            }
        }
        return best;
    }

    private double minPower(double raw, double minimum, double maximum) {
        if (Math.abs(raw) < 0.001) return 0.0;
        return Math.signum(raw) * Range.clip(Math.abs(raw), minimum, maximum);
    }

    private double getShooterPower(double trigger) {
        if (trigger > TRIGGER_THRESHOLD) {
            if (!shooterTriggerWasPressed) {
                boostTimer.reset();
                shooterTriggerWasPressed = true;
            }
            if (boostTimer.seconds() < SHOOTER_BOOST_SECONDS) {
                return SHOOTER_BOOST_POWER;
            }
            return Range.clip(trigger, 0.0, 1.0) * SHOOTER_HOLD_POWER;
        }
        shooterTriggerWasPressed = false;
        return 0.0; // No aggressive reverse-braking pulse.
    }

    private void setIntakePower(double power) {
        power = Range.clip(power, -1.0, 1.0);
        if (Double.isNaN(lastIntake) || Math.abs(power - lastIntake) > 0.001) {
            intake.setPower(power); lastIntake = power;
        }
    }

    private void setShooterPower(double power) {
        power = Range.clip(power, -1.0, 1.0);
        if (Double.isNaN(lastShooter) || Math.abs(power - lastShooter) > 0.001) {
            shooter.setPower(power); lastShooter = power;
        }
    }

    private void setGuidePositions(double left, double right) {
        left = Range.clip(left, 0.0, 1.0);
        right = Range.clip(right, 0.0, 1.0);
        if (Double.isNaN(lastLeftServo) || Math.abs(left - lastLeftServo) > 0.001) {
            leftServo.setPosition(left); lastLeftServo = left;
        }
        if (Double.isNaN(lastRightServo) || Math.abs(right - lastRightServo) > 0.001) {
            rightServo.setPosition(right); lastRightServo = right;
        }
    }

    private void setWindmillPosition(double position) {
        position = Range.clip(position, 0.0, 1.0);
        if (Double.isNaN(lastWindmillServo)
                || Math.abs(position - lastWindmillServo) > 0.001) {
            windmillServo.setPosition(position);
            lastWindmillServo = position;
        }
    }

    private void stopAll() {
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
