package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

@TeleOp(name = "Husky Lens V3", group = "Linear OpMode")
@Disabled  // old version, hidden from the Driver Station; use TeleOpCode for matches
@SuppressWarnings({"FieldCanBeLocal", "unused"})
public class HLV3 extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;

    private DcMotor intake = null;
    private DcMotor shooter = null;
    private Servo leftServo = null;
    private Servo rightServo = null;
    private Servo windmillServo = null;

    private HuskyLens huskyLens = null;

    private final ElapsedTime brakeTimer = new ElapsedTime();
    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean wasTriggerPressed = false;
    private boolean hasShot = false;

    private static final double SPEED_SCALE = 1.0;
    private double lastLF = 0, lastRF = 0, lastLB = 0, lastRB = 0;
    private double lastIntake = 0, lastShooter = 0;
    private double lastLServo = -1, lastRServo = -1, lastWServo = -1;
    private int loopCounter = 0;

    private static final int TARGET_X = 160;
    private static final int TARGET_Y = 215;
    private static final int DEADZONE_X = 10;
    private static final double TURN_GAIN = 0.0045;
    private static final double STRAFE_GAIN = 0.004;
    private static final double DRIVE_GAIN = 0.0055;
    private static final double MIN_TRACK_SPEED = 0.14;
    private static final double MAX_TRACK_SPEED = 0.45;

    @Override
    public void runOpMode() {
        telemetry.addData("", "Initializing Hardware...");
        telemetry.update();

        leftFrontDrive  = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "rightback");

        intake  = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");

        leftServo     = hardwareMap.get(Servo.class, "servo_1");
        rightServo    = hardwareMap.get(Servo.class, "servo_2");
        windmillServo = hardwareMap.get(Servo.class, "servo_3");

        huskyLens = hardwareMap.get(HuskyLens.class, "huskyLens");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("", "Ready! Hold B to Auto-Intake Pollen.");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            loopCounter++;

            double drive  = stick(-gamepad1.left_stick_y);
            double strafe = stick(gamepad1.left_stick_x);
            double turn   = stick(gamepad1.right_stick_x);
            double intakePower = Range.clip(-gamepad1.left_trigger, -1.0, 1.0);

            String visionStatus = "Manual Drive";

            if (gamepad1.b) {
                intakePower = -1.0;

                HuskyLens.Block[] blocks = huskyLens.blocks();
                HuskyLens.Block bestBall = selectBestBlock(blocks);

                if (bestBall != null) {
                    int errorX = bestBall.x - TARGET_X;
                    int errorY = TARGET_Y - bestBall.y;

                    if (Math.abs(errorX) > DEADZONE_X) {
                        turn   = applyMinPower(errorX * TURN_GAIN, MIN_TRACK_SPEED, MAX_TRACK_SPEED);
                        strafe = applyMinPower(errorX * STRAFE_GAIN, MIN_TRACK_SPEED, MAX_TRACK_SPEED * 0.8);
                    } else {
                        turn = 0;
                        strafe = 0;
                    }
                    if (errorY > 0) {
                        drive = applyMinPower(errorY * DRIVE_GAIN, 0.22, MAX_TRACK_SPEED);
                    } else {
                        drive = 0.25;
                    }

                    visionStatus = String.format(Locale.US, "Locked (X:%d, Y:%d, Area:%d)",
                            bestBall.x, bestBall.y, bestBall.width * bestBall.height);
                } else {
                    visionStatus = "Searching (Manual Override Active)";
                }
            }

            double lfPower = drive + strafe + turn;
            double rfPower = drive - strafe - turn;
            double lbPower = drive - strafe + turn;
            double rbPower = drive + strafe - turn;

            double max = Math.max(Math.abs(lfPower), Math.abs(rfPower));
            max = Math.max(max, Math.abs(lbPower));
            max = Math.max(max, Math.abs(rbPower));

            if (max > 1.0) {
                lfPower /= max;
                rfPower /= max;
                lbPower /= max;
                rbPower /= max;
            }

            lfPower *= SPEED_SCALE;
            rfPower *= SPEED_SCALE;
            lbPower *= SPEED_SCALE;
            rbPower *= SPEED_SCALE;

            if (lfPower != lastLF) { leftFrontDrive.setPower(lfPower); lastLF = lfPower; }
            if (rfPower != lastRF) { rightFrontDrive.setPower(rfPower); lastRF = rfPower; }
            if (lbPower != lastLB) { leftBackDrive.setPower(lbPower); lastLB = lbPower; }
            if (rbPower != lastRB) { rightBackDrive.setPower(rbPower); lastRB = rbPower; }

            // 4. Shooter Boost & Safe Brake Logic
            double shooterPower;
            double boostDuration = 0.21;
            double boostPower = 1.0;

            if (gamepad1.right_trigger > 0.0) {
                if (!wasTriggerPressed) {
                    boostTimer.reset();
                    wasTriggerPressed = true;
                    hasShot = true;
                }

                if (boostTimer.seconds() < boostDuration) {
                    shooterPower = boostPower;
                } else {
                    shooterPower = Range.clip(gamepad1.right_trigger, -0.5, 0.5);
                }
            } else {
                if (wasTriggerPressed) {
                    brakeTimer.reset();
                    wasTriggerPressed = false;
                }

                if (hasShot && brakeTimer.seconds() < 0.20) {
                    shooterPower = -1.0;
                } else {
                    shooterPower = 0.0;
                }
            }

            if (intakePower != lastIntake)   { intake.setPower(intakePower); lastIntake = intakePower; }
            if (shooterPower != lastShooter) { shooter.setPower(shooterPower); lastShooter = shooterPower; }

            double targetLServo;
            double targetRServo;

            if (gamepad1.right_bumper) {
                targetRServo = 0.0;
                targetLServo = 1.0;
            } else if (gamepad1.left_bumper) {
                targetLServo = 0.0;
                targetRServo = 1.0;
            } else {
                targetRServo = 0.5;
                targetLServo = 0.5;
            }

            double targetWServo = (gamepad1.right_trigger > 0.5) ? 0.0 : 0.5;

            if (targetLServo != lastLServo) { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
            if (targetRServo != lastRServo) { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }
            if (targetWServo != lastWServo) { windmillServo.setPosition(targetWServo); lastWServo = targetWServo; }

            if (loopCounter % 10 == 0) {
                telemetry.addData("", "%.2f s", runtime.seconds());
                telemetry.addData("", visionStatus);
                telemetry.addData("", "%.2f / %.2f", lastIntake, lastShooter);
                telemetry.addData("", "%.2f / %.2f / %.2f / %.2f",
                        lastLF, lastRF, lastLB, lastRB);
                telemetry.update();
            }
        }
    }

    private HuskyLens.Block selectBestBlock(HuskyLens.Block[] blocks) {
        HuskyLens.Block best = null;

        int largestArea = 150; // Minimum pixel area (e.g. ~12x12 px) to ignore background noise
        for (HuskyLens.Block b : blocks) {
            int area = b.width * b.height;

            if (area > largestArea) {
                largestArea = area;
                best = b;
            }
        }
        return best;
    }

    private double applyMinPower(double rawPower, double minPower, double maxPower) {
        if (Math.abs(rawPower) < 0.01) return 0.0;

        double sign = Math.signum(rawPower);
        double mag = Range.clip(Math.abs(rawPower), minPower, maxPower);
        return sign * mag;
    }

    /** Sticks rarely rest at exactly 0; treat small readings as 0 so the motors get 0 power and BRAKE. */
    private static double stick(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }
}
