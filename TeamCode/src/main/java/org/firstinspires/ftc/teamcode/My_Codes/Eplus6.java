package org.firstinspires.ftc.teamcode.My_Codes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Everything+V6", group = "Linear OpMode")
@Disabled  // old version, hidden from the Driver Station; use TeleOpCode for matches
@SuppressWarnings({"unused", "FieldCanBeLocal"})
public class Eplus6 extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();

    private boolean wasTriggerPressed = false;

    private static final double SPEED_SCALE = 1.0;

    private double targetRpm = 1400.0;
    private static final double RPM_STEP = 25.0;
    private static final double MIN_RPM = 1000.0;
    private static final double MAX_RPM = 2500.0;  // ticks/s; the shooter tops out around 2560

    // Same shooter controller as TeleOpCode (TeleOpOnMain). The shooter encoder counts opposite to motor
    // power, so the hub's built-in setVelocity() just runs full power. Flip the reading and run our own:
    //   power = (F * target + P * (target - measured)) / 32767
    private static final double SHOOTER_P = 76.545;
    private static final double SHOOTER_F = 12.6;
    private static final double SHOOTER_ENCODER_SIGN = -1.0;
    private static final double BOOST_DURATION = 0.0;

    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    private double lastLF = 0, lastRF = 0, lastLB = 0, lastRB = 0;
    private double lastLServo = -1, lastRServo = -1, lastWServo = -1;
    private double lastShooterPower = 0.0;
    private double lastVelocityError = 0.0;

    private int loopCounter = 10;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        DcMotor leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        DcMotor rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        DcMotor leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        DcMotor rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        Servo leftServo = hardwareMap.get(Servo.class, "servo_1");
        Servo rightServo = hardwareMap.get(Servo.class, "servo_2");
        Servo windmillServo = hardwareMap.get(Servo.class, "servo_3");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // BRAKE: the robot stops when the sticks are released instead of sliding
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // encoder still reads; we do the velocity control

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Status", "Ready to start");
        telemetry.update();

        waitForStart();
        runtime.reset();

        final ElapsedTime boostTimer = new ElapsedTime();

        while (opModeIsActive()) {
            loopCounter++;

            double drive = stick(-gamepad1.left_stick_y);
            double strafe = stick(gamepad1.left_stick_x);
            double turn = stick(gamepad1.right_stick_x);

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

            // D-Pad Left & Right: Adjust Target Velocity (ticks/s)
            if (gamepad1.dpad_right && !lastDpadRight) {
                targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
            }
            lastDpadRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !lastDpadLeft) {
                targetRpm = Math.max(MIN_RPM, targetRpm - RPM_STEP);
            }
            lastDpadLeft = gamepad1.dpad_left;

            double intakePower = -gamepad1.left_trigger;
            intakePower = Range.clip(intakePower, -1.0, 1.0);

            double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
            double shooterPower;

            if (gamepad1.right_trigger > 0.0) {
                if (!wasTriggerPressed) {
                    boostTimer.reset();
                    wasTriggerPressed = true;
                }

                if (BOOST_DURATION > 0.0 && boostTimer.seconds() < BOOST_DURATION) {
                    shooterPower = 1.0;
                } else {
                    lastVelocityError = targetRpm - measured;
                    double rawPower = (SHOOTER_F * targetRpm + SHOOTER_P * lastVelocityError) / 32767.0;
                    shooterPower = Range.clip(rawPower, 0.0, 1.0);
                }
            } else {
                wasTriggerPressed = false;
                lastVelocityError = targetRpm - measured;
                shooterPower = 0.0;
            }

            if (shooterPower != lastShooterPower) {
                shooter.setPower(shooterPower);
                lastShooterPower = shooterPower;
            }
            intake.setPower(intakePower);

            double targetLServo;
            double targetRServo;

            if (gamepad1.dpad_up) {
                targetRServo = 0.0;
                targetLServo = 1.0;
            } else if (gamepad1.dpad_down) {
                targetLServo = 0.0;
                targetRServo = 1.0;
            } else {
                targetRServo = 0.5;
                targetLServo = 0.5;
            }

            double targetWServo;

            if (gamepad1.right_bumper) {
                targetWServo = 0.0;
            } else if (gamepad1.left_bumper) {
                targetWServo = 1.0;
            } else {
                targetWServo = 0.5;
            }

            if (targetLServo != lastLServo) { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
            if (targetRServo != lastRServo) { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }
            if (targetWServo != lastWServo) { windmillServo.setPosition(targetWServo); lastWServo = targetWServo; }

            if (loopCounter % 10 == 0) {
                telemetry.addData("Run Time", "%.2f s", runtime.seconds());
                telemetry.addData("Shooter target (D-pad L/R)", "%.0f ticks/s", targetRpm);
                telemetry.addData("Shooter Velocity", "%.1f ticks/s", measured);
                telemetry.addData("Shooter Error", "%.1f ticks/s", lastVelocityError);
                telemetry.addData("Shooter Power", "%.2f", lastShooterPower);
                telemetry.addData("Windmill servo", "%.2f", lastWServo);
                telemetry.addData("Left servo", "%.2f", lastLServo);
                telemetry.addData("Right servo", "%.2f", lastRServo);

                telemetry.addData("Left front wheel", "%.2f", lastLF);
                telemetry.addData("Left back wheel", "%.2f", lastLB);
                telemetry.addData("Right front wheel", "%.2f", lastRF);
                telemetry.addData("Right back wheel", "%.2f", lastRB);
                telemetry.update();
            }
        }
    }

    /** Sticks rarely rest at exactly 0; treat small readings as 0 so the motors get 0 power and BRAKE. */
    private static double stick(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }
}
