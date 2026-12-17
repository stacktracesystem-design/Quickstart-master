package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Everything+V5", group = "Linear Opmode")
@Disabled  // old version, hidden from the Driver Station; use TeleOpCode for matches
@SuppressWarnings({"unused", "FieldCanBeLocal"})
public class Eplus5 extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();
    private boolean wasTriggerPressed = false;

    private static final double SPEED_SCALE = 1.0;

    private double lastLF = 0, lastRF = 0, lastLB = 0, lastRB = 0;
    private double lastLServo = -1, lastRServo = -1, lastWServo = -1;

    private int loopCounter = 0;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        DcMotor leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        DcMotor rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        DcMotor leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        DcMotor rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor shooter = hardwareMap.get(DcMotor.class, "shooter");

        Servo leftServo = hardwareMap.get(Servo.class, "servo_1");
        Servo rightServo = hardwareMap.get(Servo.class, "servo_2");
        Servo windmill_servo = hardwareMap.get(Servo.class, "servo_3");

        final ElapsedTime brakeTimer = new ElapsedTime();
        final ElapsedTime boostTimer = new ElapsedTime();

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

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Status", "Ready to start");
        telemetry.update();

        waitForStart();
        runtime.reset();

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
                lfPower /=max; rfPower /=max; lbPower /=max; rbPower /=max;
            }

            lfPower *= SPEED_SCALE; rfPower *= SPEED_SCALE; lbPower *= SPEED_SCALE; rbPower *= SPEED_SCALE;

            if (lfPower != lastLF) { leftFrontDrive.setPower(lfPower); lastLF = lfPower; }
            if (rfPower != lastRF) { rightFrontDrive.setPower(rfPower); lastRF = rfPower; }
            if (lbPower != lastLB) { leftBackDrive.setPower(lbPower); lastLB = lbPower; }
            if (rbPower != lastRB) { rightBackDrive.setPower(rbPower); lastRB = rbPower; }

            double IntakePower = -gamepad1.left_trigger;
            IntakePower = Range.clip(IntakePower, -1.0, 1.0);

            double ShooterPower = 0.0;
            double boostDuration = 0.21;
            double boostPower = 1.0;

            if (gamepad1.right_trigger > 0.0) {
                if (!wasTriggerPressed) {
                    boostTimer.reset();
                    wasTriggerPressed = true;
                }

                if (boostTimer.seconds() < boostDuration) {
                    ShooterPower = boostPower;
                } else {
                    ShooterPower = Range.clip(gamepad1.right_trigger, -0.5, 0.5);
                }
            } else {
                if (wasTriggerPressed) {
                    brakeTimer.reset();
                    wasTriggerPressed = false;
                }

                if (brakeTimer.seconds() < 0.20) {
                    ShooterPower = Range.clip(-1.0, -1.0, 1.0);
                } else {
                    ShooterPower = 0.0;
                }
            }
            intake.setPower(IntakePower);
            shooter.setPower(ShooterPower);

            double targetLServo = lastLServo;
            double targetRServo = lastRServo;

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


            double targetWServo = 0.0;
            if (gamepad1.right_trigger > 0.5) {
                targetWServo = 0.0;   // servo range is 0..1 (-1.0 was clipped to 0.0 anyway)
            } else {
                targetWServo = 0.5;
            }


            if (targetLServo != lastLServo)     { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
            if (targetRServo != lastRServo)     { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }
            if (targetWServo != lastWServo)     { windmill_servo.setPosition(targetWServo);lastWServo = targetWServo; }

            if (loopCounter % 10 == 0) {
                telemetry.addData("Run Time", "%.2f s", runtime.seconds());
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
