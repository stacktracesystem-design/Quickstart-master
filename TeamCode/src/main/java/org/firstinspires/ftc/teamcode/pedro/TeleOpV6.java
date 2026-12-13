//Everything+ Code V5
package org.firstinspires.ftc.teamcode.pedro;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/*
 * Controls (gamepad1):
 *   Left stick       - drive / strafe
 *   Right stick X    - turn
 *   B (press)        - toggle slow mode for lining up shots
 *   Left trigger     - intake
 *   Right trigger    - shooter only (short full-power boost, then holds a velocity scaled by the trigger)
 *   A (hold)         - windmill (feeds POLLEN into the shooter), separate from the shooter
 *   D-pad up/down    - shooter speed +/- SHOOTER_TPS_STEP (one change per press)
 *   D-pad right/left - shooter P +/- step   (live tuning, only if SHOOTER_LIVE_TUNING)
 *   Back (press)     - cycle the P tuning step size
 *   X (hold)         - windmill reversed (backs POLLEN out)
 *   Right bumper     - left servo 1.0 / right servo 0.0
 *   Left bumper      - left servo 0.0 / right servo 1.0
 */
@TeleOp(name = "TeleOpCode", group = "Linear Opmode")
public class TeleOpV6 extends LinearOpMode {

    // ---- Tuning constants ----
    private static final double SPEED_SCALE = 1.0;
    private static final double SLOW_MODE_SCALE = 0.4;     // drive speed while slow mode is on (B toggles)

    private static final double TRIGGER_DEADBAND = 0.05;   // ignore stick/trigger noise
    private static final double WRITE_EPSILON = 0.01;      // smaller power changes are not sent to the motor

    private static final double SHOOTER_BOOST_POWER = 1.0;
    private static final double SHOOTER_BOOST_TIME = 0.21; // seconds of full power on press
    private static final double SHOOTER_MAX_HOLD_POWER = 0.5; // trigger past this = full target velocity
    private static final double SHOOTER_START_TPS = 1200;  // TUNE: starting speed, ticks/sec at full trigger
    private static final double SHOOTER_TPS_STEP = 50;     // D-pad up/down changes the speed by this much
    private static final double SHOOTER_MIN_TPS = 0;
    private static final double SHOOTER_MAX_TPS = 2500;    // just under the measured ~2560 at full power
    // The shooter encoder counts opposite to motor power (reads about -2560 at full power), so the hub's
    // built-in velocity PID just runs full power. We flip the reading and run our own controller instead.
    private static final double SHOOTER_ENCODER_SIGN = -1.0; // set to +1 if the motor wires get fixed

    // ---- Shooter PIDF (from PIDFv2) ----
    // Same units as PIDFv2 / the SDK:  power = (F * target + P * (target - measured)) / 32767
    // Tune P live with D-pad right/left (telemetry shows it), then paste the number here. F is set here only.
    private static final double SHOOTER_P = 76.545;          // TUNE: starts equal to the old 0.001 power per tps
    private static final double SHOOTER_F = 12.6;            // TUNE: 32767 / 2560 (measured max tps)
    private static final boolean SHOOTER_LIVE_TUNING = true; // set false for matches so the D-pad can't change it
    private static final double[] TUNING_STEPS = {10.0, 1.0, 0.1, 0.01, 0.001};

    private static final double SERVO_CENTER = 0.5;
    private static final double WINDMILL_ACTIVE = 0.0;     // servo range is 0..1 (was -1.0, which the SDK clips to 0)
    private static final double WINDMILL_REST = 0.5;
    private static final double WINDMILL_REVERSE = 1.0;    // full speed the other way (hold X)

    private static final int TELEMETRY_EVERY_N_LOOPS = 10;

    // ---- Hardware ----
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo leftServo, rightServo, windmillServo;
    private List<LynxModule> hubs;

    // ---- State ----
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean wasShooterPressed = false;
    private boolean slowMode = false;
    private boolean wasBPressed = false;

    // Shooter PIDF / speed (live-tunable)
    private double shooterP = SHOOTER_P, shooterF = SHOOTER_F;
    private int stepIndex = 1;                 // starts at 1.0
    private double shooterTargetTps = SHOOTER_START_TPS;
    private boolean lastBack, lastUp, lastDown, lastLeft, lastRight;

    // Cached outputs: only send hardware writes when a value changes (saves loop time)
    private double lastLF = Double.NaN, lastRF = Double.NaN, lastLB = Double.NaN, lastRB = Double.NaN;
    private double lastIntake = Double.NaN;
    private double lastShooter = Double.NaN;      // power, or velocity (tps) when lastShooterVelocity
    private boolean lastShooterVelocity = false;
    private double lastShooterPower = 0.0;        // power actually sent to the shooter (shown in telemetry)
    private double lastLServo = Double.NaN, lastRServo = Double.NaN, lastWServo = Double.NaN;

    private int loopCounter = 0;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addData("Status", "Ready to start");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            loopCounter++;
            // One bulk read per hub per loop, done only if something reads the hub
            for (LynxModule hub : hubs) hub.clearBulkCache();

            updateDrive();
            updateIntake();
            updateShooterTuning();
            updateShooter();
            updateServos();

            if (loopCounter % TELEMETRY_EVERY_N_LOOPS == 0) {
                updateTelemetry();
            }
        }

        stopAll();
    }

    private void initHardware() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");
        windmillServo = hardwareMap.get(Servo.class, "servo_3");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        // Drive motors: open-loop (no matter what the last OpMode left), hold position when sticks are released
        for (DcMotor m : new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Shooter: velocity control so shots stay the same as the battery drains (needs the encoder cable)
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // encoder still reads; we do the velocity control
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // stops fast on release instead of coasting
    }

    /** Deadband, then square while keeping the sign: finer control at low speed, same top speed. */
    private static double shapeStick(double v) {
        if (Math.abs(v) < TRIGGER_DEADBAND) return 0.0;
        return v * Math.abs(v);
    }

    private void updateDrive() {
        double drive = shapeStick(-gamepad1.left_stick_y);
        double strafe = shapeStick(gamepad1.left_stick_x);
        double turn = shapeStick(gamepad1.right_stick_x);

        double lf = drive + strafe + turn;
        double rf = drive - strafe - turn;
        double lb = drive - strafe + turn;
        double rb = drive + strafe - turn;

        // Normalize so no wheel exceeds 1.0 while keeping the ratios
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                                            Math.max(Math.abs(lb), Math.abs(rb))));
        // B toggles slow mode on each press (not while held)
        if (gamepad1.b && !wasBPressed) slowMode = !slowMode;
        wasBPressed = gamepad1.b;
        double scale = (slowMode ? SLOW_MODE_SCALE : SPEED_SCALE) / max;

        lastLF = setIfChanged(leftFrontDrive, lf * scale, lastLF);
        lastRF = setIfChanged(rightFrontDrive, rf * scale, lastRF);
        lastLB = setIfChanged(leftBackDrive, lb * scale, lastLB);
        lastRB = setIfChanged(rightBackDrive, rb * scale, lastRB);
    }

    private void updateIntake() {
        double power = gamepad1.left_trigger > TRIGGER_DEADBAND ? -gamepad1.left_trigger : 0.0;
        lastIntake = setIfChanged(intake, power, lastIntake);
    }

    private void updateShooter() {
        double trigger = gamepad1.right_trigger;

        if (trigger > TRIGGER_DEADBAND) {
            if (!wasShooterPressed) {
                boostTimer.reset();
                wasShooterPressed = true;
                // FLOAT while shooting: when the speed overshoots and the controller asks for 0 power,
                // the flywheel coasts down instead of being braked hard (which made the speed oscillate)
                shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
            if (boostTimer.seconds() < SHOOTER_BOOST_TIME) {
                setShooterPower(SHOOTER_BOOST_POWER);
            } else {
                // Same trigger feel as before: past SHOOTER_MAX_HOLD_POWER is full target velocity
                double fraction = Range.clip(trigger, 0.0, SHOOTER_MAX_HOLD_POWER) / SHOOTER_MAX_HOLD_POWER;
                setShooterVelocity(fraction * shooterTargetTps);
            }
        } else {
            // Released: switch back to BRAKE so the flywheel stops right away instead of coasting
            if (wasShooterPressed) {
                shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                wasShooterPressed = false;
            }
            setShooterPower(0.0);
        }
    }

    private void setShooterPower(double power) {
        if (lastShooterVelocity || power != lastShooter) {
            shooter.setPower(power);
            lastShooter = power;
            lastShooterPower = power;
            lastShooterVelocity = false;
        }
    }

    /**
     * D-pad up/down changes the shooter speed by SHOOTER_TPS_STEP. With SHOOTER_LIVE_TUNING,
     * D-pad right/left changes P by the current step, and Back cycles the step. One change per press.
     */
    private void updateShooterTuning() {
        boolean back = gamepad1.back;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

        if (up && !lastUp) shooterTargetTps = Math.min(SHOOTER_MAX_TPS, shooterTargetTps + SHOOTER_TPS_STEP);
        if (down && !lastDown) shooterTargetTps = Math.max(SHOOTER_MIN_TPS, shooterTargetTps - SHOOTER_TPS_STEP);
        if (SHOOTER_LIVE_TUNING) {
            double step = TUNING_STEPS[stepIndex];
            if (back && !lastBack) stepIndex = (stepIndex + 1) % TUNING_STEPS.length;
            if (right && !lastRight) shooterP += step;
            if (left && !lastLeft) shooterP = Math.max(0.0, shooterP - step);
        }
        lastBack = back; lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
    }

    /** Software PIDF (P + F) velocity control, run every loop (encoder sign corrected). */
    private void setShooterVelocity(double tps) {
        double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
        double power = (shooterF * tps + shooterP * (tps - measured)) / 32767.0;
        power = Range.clip(power, 0.0, 1.0);
        if (!lastShooterVelocity || Math.abs(power - lastShooterPower) > WRITE_EPSILON) {
            shooter.setPower(power);
            lastShooterPower = power;
        }
        lastShooter = tps;
        lastShooterVelocity = true;
    }

    private void updateServos() {
        double targetL, targetR;
        if (gamepad1.right_bumper) {
            targetL = 1.0;
            targetR = 0.0;
        } else if (gamepad1.left_bumper) {
            targetL = 0.0;
            targetR = 1.0;
        } else {
            targetL = SERVO_CENTER;
            targetR = SERVO_CENTER;
        }

        // Windmill is its own control: hold A to feed (independent of the shooter)
        double targetW = gamepad1.a ? WINDMILL_ACTIVE          // A: feed
                : gamepad1.x ? WINDMILL_REVERSE             // X: run backwards
                : WINDMILL_REST;

        lastLServo = setIfChanged(leftServo, targetL, lastLServo);
        lastRServo = setIfChanged(rightServo, targetR, lastRServo);
        lastWServo = setIfChanged(windmillServo, targetW, lastWServo);
    }

    @SuppressLint("DefaultLocale")
    private void updateTelemetry() {
        telemetry.addData("Run Time", "%.2f s", runtime.seconds());
        telemetry.addData("Drive LF/RF", "%.2f / %.2f", lastLF, lastRF);
        telemetry.addData("Drive LB/RB", "%.2f / %.2f", lastLB, lastRB);
        telemetry.addData("Slow mode", slowMode ? "ON (B to turn off)" : "off");
        telemetry.addData("Intake", "%.2f", lastIntake);
        telemetry.addData("Shooter", lastShooterVelocity
                ? String.format("target %.0f tps", lastShooter)
                : String.format("power %.2f", lastShooter));
        double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
        telemetry.addData("Shooter tps", "%.0f (power %.2f)", measured, lastShooterPower);
        telemetry.addData("Shooter speed (D-pad up/down)", "%.0f tps", shooterTargetTps);
        if (lastShooterVelocity) telemetry.addData("Shooter error", "%.0f", lastShooter - measured);
        telemetry.addData("PIDF", "P %.3f  F %.3f  step %s (Back)%s", shooterP, shooterF,
                TUNING_STEPS[stepIndex], SHOOTER_LIVE_TUNING ? "" : " [tuning off]");
        telemetry.addData("Servo L/R", "%.2f / %.2f", lastLServo, lastRServo);
        telemetry.addData("Windmill servo", "%.2f", lastWServo);
        telemetry.update();
    }

    private void stopAll() {
        for (DcMotor m : new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive, intake, shooter}) {
            m.setPower(0.0);
        }
    }

    /**
     * Writes a motor power only when it changed by more than WRITE_EPSILON.
     * Stopping (0) and full power (+/-1) are always sent exactly.
     */
    private static double setIfChanged(DcMotor motor, double power, double last) {
        boolean exactTarget = power == 0.0 || Math.abs(power) >= 1.0;
        if (Double.isNaN(last)
                || Math.abs(power - last) > WRITE_EPSILON
                || (exactTarget && power != last)) {
            motor.setPower(power);
            return power;
        }
        return last;
    }

    private static double setIfChanged(Servo servo, double position, double last) {
        if (position != last) servo.setPosition(position);
        return position;
    }
}
