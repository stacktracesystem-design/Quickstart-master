//Everything+ Code V8 (Pedro-tuned drive + position hold, driver POV heading)
package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * Controls (gamepad1)
 *   Left stick ........ drive (driver POV: push away = robot goes away from you)
 *   Right stick X ..... turn
 *   Sticks released ... robot HOLDS its spot (Pedro Foresight, tuned values)
 *   Left trigger ...... intake (windmill also feeds)
 *   Right trigger ..... shooter (boost, then hold); windmill feeds when > 0.5
 *   Right/Left bumper . side servos
 *   D-pad left ........ windmill unjam (reverse)
 *   OPTIONS / BACK .... re-zero driver POV (point robot straight away from you first)
 *
 * All servos are dual-mode in CONTINUOUS mode, configured as "Servo":
 *   setPosition(0.0) = full one way, 0.5 = stop, 1.0 = full other way
 */
@Configurable
@TeleOp(name = "Everything+V8", group = "Linear Opmode")
public class Eplus extends LinearOpMode {

    // ---- Live-tunable in Panels ----
    public static boolean POSITION_HOLD = true;  // Pedro holds the robot still when sticks are released
    public static boolean HEADING_HOLD = true;   // keeps the robot straight while driving (anti-drift)
    public static double HEADING_KP = 1.0;
    public static double CORRECTION_SIGN = 1;    // flip to -1 if the robot spins when driving straight
    public static double DEADBAND = 0.05;
    public static double SPEED_SCALE = 1.0;
    public static double START_FACING_DEG = 0;   // which way the robot faces (from the driver) at START

    public static double WINDMILL_FEED = 0.0;
    public static double WINDMILL_UNJAM = 1.0;
    public static double WINDMILL_STOP = 0.5;

    private final ElapsedTime runtime = new ElapsedTime();
    private Follower follower;
    private double driverOffset = 0;
    private double targetHeading = 0;

    private final ElapsedTime brakeTimer = new ElapsedTime();
    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean wasTriggerPressed = false;

    private DcMotor intake = null;
    private DcMotor shooter = null;

    private Servo leftServo = null;
    private Servo rightServo = null;
    private Servo windmill_servo = null;

    private double lastLServo = -1, lastRServo = -1, lastWServo = -1;
    private int loopCounter = 0;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initializing");
        telemetry.update();

        // Pedro Follower = your tuned Mecanum + Pinpoint + Foresight from Constants.java
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");
        windmill_servo = hardwareMap.get(Servo.class, "servo_3");

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addData("Status", "Ready to start");
        telemetry.update();

        waitForStart();
        runtime.reset();

        follower.update();
        double startHeading = follower.pose().heading();
        driverOffset = startHeading - Math.toRadians(START_FACING_DEG);
        targetHeading = startHeading;

        while (opModeIsActive()) {
            loopCounter++;

            // ---------------- Drive (Pedro + driver POV) ----------------
            double heading = follower.pose().heading();

            if (gamepad1.options || gamepad1.back) {
                driverOffset = heading;
                targetHeading = heading;
            }

            double drive = -gamepad1.left_stick_y * SPEED_SCALE;
            double strafe = gamepad1.left_stick_x * SPEED_SCALE;
            double turn = gamepad1.right_stick_x * SPEED_SCALE;

            boolean turning = Math.abs(turn) > DEADBAND;
            boolean moving = Math.abs(drive) > DEADBAND || Math.abs(strafe) > DEADBAND;

            if (!moving) { drive = 0; strafe = 0; }
            if (!turning) turn = 0;

            if (turning || !HEADING_HOLD) {
                targetHeading = heading;          // driver is turning: remember new heading
            } else if (moving) {
                turn = CORRECTION_SIGN * HEADING_KP * angleWrap(targetHeading - heading); // fix drift
            }

            double driverHeading = angleWrap(heading - driverOffset);
            DrivePowers powers = ManualDrive.fieldCentric(drive, strafe, turn, driverHeading);

            if (POSITION_HOLD) {
                ManualDrive.driveOrHold(follower, powers);  // sticks released -> Pedro holds the spot
            } else {
                follower.manual(powers);
            }
            follower.update();

            // ---------------- Intake ----------------
            double intakePower = Range.clip(-gamepad1.left_trigger, -1.0, 1.0);

            // ---------------- Shooter ----------------
            double shooterPower;
            double boostDuration = 0.21;
            double boostPower = 1.0;

            if (gamepad1.right_trigger > 0.0) {
                if (!wasTriggerPressed) {
                    boostTimer.reset();
                    wasTriggerPressed = true;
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
                shooterPower = (brakeTimer.seconds() < 0.20) ? -1.0 : 0.0;
            }

            intake.setPower(intakePower);
            shooter.setPower(shooterPower);

            // ---------------- Side servos ----------------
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

            // ---------------- Windmill ----------------
            double targetWServo;
            if (gamepad1.dpad_left) {
                targetWServo = WINDMILL_UNJAM;
            } else if (gamepad1.right_trigger > 0.5 || gamepad1.left_trigger > 0.1) {
                targetWServo = WINDMILL_FEED;
            } else {
                targetWServo = WINDMILL_STOP;
            }

            if (targetLServo != lastLServo) { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
            if (targetRServo != lastRServo) { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }
            if (targetWServo != lastWServo) { windmill_servo.setPosition(targetWServo); lastWServo = targetWServo; }

            // ---------------- Telemetry ----------------
            if (loopCounter % 10 == 0) {
                telemetry.addData("Run Time", "%.2f s", runtime.seconds());
                telemetry.addData("Mode", (moving || turning) ? "DRIVING" : (POSITION_HOLD ? "HOLDING" : "IDLE"));
                telemetry.addData("Robot heading", "%.1f deg", Math.toDegrees(heading));
                telemetry.addData("Driver POV heading", "%.1f deg", Math.toDegrees(driverHeading));
                telemetry.addData("X / Y", "%.1f / %.1f in", follower.pose().x(), follower.pose().y());
                telemetry.addData("Windmill", targetWServo == WINDMILL_FEED ? "FEED"
                        : targetWServo == WINDMILL_UNJAM ? "UNJAM" : "STOP");
                telemetry.addData("Shooter power", "%.2f", shooterPower);
                telemetry.update();
            }
        }
    }

    private static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}