package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.annotation.SuppressLint;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Autonomous + TeleOp in one OpMode.
 *
 * Follows the BIOBUZZ match timing:
 *   AUTO        0:30  runs the RED "Flower" routine from PedroRed. Hard-stopped at 30 s.
 *                     Start on the audience wall at (36, 8), facing 90 degrees.
 *   TRANSITION  0:08  robot is fully stopped. Press gamepad1 A to start TeleOp
 *                     (or it starts on its own when the 8 s run out).
 *   TELEOP      2:00  Everything+V5 gamepad control, with a countdown and rumbles.
 *                     Every motor is stopped when the 2:00 is over.
 *
 * gamepad1 BACK during AUTO skips straight to the transition (for practice).
 */
@TeleOp(name = "Red Auto + TeleOp", group = "Linear Opmode")
public class RedFull extends LinearOpMode {

    // =====================================================================
    // MATCH TIMING (BIOBUZZ)
    // =====================================================================
    private static final double AUTO_SECONDS = 30.0;
    private static final double TRANSITION_SECONDS = 8.0;
    private static final double TELEOP_SECONDS = 120.0;
    private static final double WARN_SECONDS = 30.0;   // rumble once at 0:30 left
    private static final double FINAL_SECONDS = 10.0;  // rumble again at 0:10 left

    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean warnedLate = false;
    private boolean warnedFinal = false;

    // =====================================================================
    // AUTO (from PedroRed)
    // =====================================================================

    // ---- Tune these on the real field ----
    private static final double LAUNCH_MS = 2500;  // feed window: time to launch 4 POLLEN
    private static final double SHOVEL_MS = 1500;  // time for the shovel to empty the FLOWER
    private static final double INTAKE_MS = 1000;  // extra time to finish intaking
    private static final double SPINUP_TIMEOUT_MS = 1500;  // max wait for the flywheel before feeding anyway
    private static final int AUTO_TELEMETRY_EVERY_N_LOOPS = 5;

    private static final String SHOOTER_NAME = "shooter";
    private static final String WINDMILL_NAME = "servo_3";
    private static final String INTAKE_NAME = "intake";

    private static final double SHOOTER_TARGET_TPS = 1200;   // TUNE: ticks/sec that scores from 30 in.
    private static final double SHOOTER_TOLERANCE_TPS = 60;  // feed only within this of target

    // ---- Shooter velocity control: PIDF from PIDFv2, run in software (auto + TeleOp) ----
    // The shooter encoder counts opposite to motor power (reads about -2560 at full power), so the
    // hub's built-in velocity PID just runs full power. We flip the reading and run P + F ourselves,
    // in the same units as PIDFv2 / the SDK:  power = (F * target + P * (target - measured)) / 32767
    private static final double SHOOTER_ENCODER_SIGN = -1.0; // set to +1 if the motor wires get fixed
    private static final double SHOOTER_P = 32.767;          // TUNE: starts equal to 0.001 power per tps
    private static final double SHOOTER_F = 12.8;            // TUNE: 32767 / 2560 (measured max tps)
    private static final double SHOOTER_WRITE_EPSILON = 0.01;
    private static final double WINDMILL_FEED = 0.0;         // full speed (servo positions are 0.0-1.0)
    private static final double WINDMILL_STOP = 0.5;         // center = stopped for a continuous servo
    private static final double WINDMILL_REVERSE = 1.0;      // full speed the other way (hold X)
    private static final double INTAKE_POWER = 1.0;          // make negative if it spits balls out

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private DcMotorEx shooter;
    private Servo windmill;
    private DcMotor intake;
    private boolean feedRequested = false;
    private double lastWindmill = -1;
    private boolean autoDone = false;
    private List<LynxModule> hubs;

    private double shooterP = SHOOTER_P, shooterF = SHOOTER_F;   // live-tunable in TeleOp
    private double shooterTargetTps = 0;                         // auto velocity target, 0 = off
    private double shooterPowerOut = Double.NaN;                 // last power sent to the shooter

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(36, 8, 90);                   // back bumper on the wall
    private final Pose firstLaunch = poseFactory.of(58, 20, 90);            // TUNE: facing the audience-side CELL
    private final Pose wallFlower = poseFactory.of(20, 48, 180);            // facing the alliance-wall FLOWER
    private final Pose wallIntake = poseFactory.of(13, 48, 180);            // 7 in. closer
    private final Pose secondLaunchControl = poseFactory.of(18, 100, 0);    // bends the path around the HIVE
    private final Pose secondLaunch = poseFactory.of(58, 122, 270);         // TUNE: facing the rear CELL
    private final Pose secondFlower = poseFactory.of(46.5, 124, 90);        // facing the top-wall FLOWER
    private final Pose secondIntake = poseFactory.of(46.5, 131, 90);        // 7 in. closer
    private final Pose park = poseFactory.of(14, 108, 270);                 // partly inside the LOADING ZONE

    // ---- Paths ----
    private Path toFirstLaunch() {
        return Paths.line(start, firstLaunch).constant(firstLaunch);
    }

    private Path toWallFlower() {
        return Paths.line(firstLaunch, wallFlower).linear(firstLaunch, wallFlower);
    }

    private Path intakeWallFlower() {
        return Paths.line(wallFlower, wallIntake).constant(wallIntake);
    }

    private Path toSecondLaunch() {
        return Paths.curve(wallIntake, secondLaunchControl, secondLaunch).linear(wallIntake, secondLaunch);
    }

    private Path toSecondFlower() {
        return Paths.line(secondLaunch, secondFlower).linear(secondLaunch, secondFlower);
    }

    private Path intakeSecondFlower() {
        return Paths.line(secondFlower, secondIntake).constant(secondIntake);
    }

    private Path backToSecondLaunch() {
        return Paths.line(secondIntake, secondLaunch).linear(secondIntake, secondLaunch);
    }

    private Path parkPath() {
        return Paths.line(secondLaunch, park).constant(park);
    }

    // ---- Hardware ----
    private void initMechanisms() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);          // same as TeleOp
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // encoder still reads; we do the velocity control
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // let the flywheel coast

        windmill = hardwareMap.get(Servo.class, WINDMILL_NAME);
        setWindmill(WINDMILL_STOP);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);   // used by both AUTO and TELEOP
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);
    }

    private void setWindmill(double position) {
        if (position != lastWindmill) {
            windmill.setPosition(position);
            lastWindmill = position;
        }
    }

    // ---- Launch procedure ----
    // 1. spinUp()         flywheel starts while the robot drives to the launch spot
    // 2. startFeeding()   asks for POLLEN to be fed (only once the flywheel is at speed)
    // 3. updateLauncher() every loop: windmill turns only while the flywheel is at speed
    // 4. stopFeeding()    windmill off, flywheel KEEPS spinning for the next launch
    // 5. stopLauncher()   windmill and flywheel off (after the last launch)

    /** Flywheel speed in ticks/sec, sign-corrected so spinning forward reads positive. */
    private double shooterTps() {
        return SHOOTER_ENCODER_SIGN * shooter.getVelocity();
    }

    private void writeShooterPower(double power) {
        boolean exact = power == 0.0 || power >= 1.0;
        if (Double.isNaN(shooterPowerOut) || Math.abs(power - shooterPowerOut) > SHOOTER_WRITE_EPSILON
                || (exact && power != shooterPowerOut)) {
            shooter.setPower(power);
            shooterPowerOut = power;
        }
    }

    /** Software PIDF (P + F) velocity control; call every loop while the flywheel should hold speed. */
    private void runShooterVelocity(double tps) {
        double power = (shooterF * tps + shooterP * (tps - shooterTps())) / 32767.0;
        writeShooterPower(Range.clip(power, 0.0, 1.0));
    }

    private void spinUp() {
        shooterTargetTps = SHOOTER_TARGET_TPS;   // updateLauncher() holds this speed every loop
    }

    /** One-sided so an overshoot counts as ready. */
    private boolean shooterAtSpeed() {
        return shooterTps() >= SHOOTER_TARGET_TPS - SHOOTER_TOLERANCE_TPS;
    }

    private void startFeeding() {
        feedRequested = true;
    }

    private void stopFeeding() {
        feedRequested = false;
        setWindmill(WINDMILL_STOP);
    }

    private void stopLauncher() {
        stopFeeding();
        shooterTargetTps = 0;
        writeShooterPower(0.0);
    }

    // Feeding is only requested after the flywheel reached speed OR SPINUP_TIMEOUT_MS ran out,
    // so the windmill is not gated on the encoder again here (a bad reading would block it).
    private void updateLauncher() {
        if (shooterTargetTps > 0) runShooterVelocity(shooterTargetTps);
        setWindmill(feedRequested ? WINDMILL_FEED : WINDMILL_STOP);
    }

    // ---- Intake ----
    private void intakeOn() { intake.setPower(INTAKE_POWER); }
    private void intakeOff() { intake.setPower(0); }

    // ---- Shovel: replace the bodies with your own code ----
    private void shovelDown() { /* TODO: shovel to the "knock pollen out" position */ }
    private void shovelUp() { /* TODO: shovel back to stowed */ }

    // ---- Routine ----
    /**
     * Drives to a launch spot and launches. The LAUNCH_MS feed window only starts
     * once the flywheel is at speed (or SPINUP_TIMEOUT_MS runs out), so no feed
     * time is wasted waiting on the flywheel. The flywheel stays spinning between
     * launches so the next launch needs no spin-up; it only stops after the last one.
     */
    private Command driveAndLaunch(Path path, boolean lastLaunch) {
        return sequential(
                instant(this::spinUp),          // no-op if it is already spinning
                follow(follower, path),
                instant(this::intakeOff),
                race(waitUntil(this::shooterAtSpeed), waitMs(SPINUP_TIMEOUT_MS)),
                instant(this::startFeeding),
                waitMs(LAUNCH_MS),
                instant(() -> {
                    if (lastLaunch) stopLauncher();
                    else stopFeeding();
                })
        );
    }

    private Command collectFlower(Path approach, Path creep) {
        return sequential(
                follow(follower, approach),
                instant(this::shovelDown),
                instant(this::intakeOn),        // intake already running while the shovel works
                waitMs(SHOVEL_MS),
                follow(follower, creep),
                waitMs(INTAKE_MS),
                instant(this::shovelUp)         // intake stays on during the drive to the launch spot
        );
    }

    private Command autoRoutine() {
        return sequential(
                driveAndLaunch(toFirstLaunch(), false),             // preloads -> TIP 1
                collectFlower(toWallFlower(), intakeWallFlower()),
                driveAndLaunch(toSecondLaunch(), false),            // 4 into the other CELL
                collectFlower(toSecondFlower(), intakeSecondFlower()),
                driveAndLaunch(backToSecondLaunch(), true),         // 8 in that CELL -> TIP 2
                follow(follower, parkPath()),
                instant(() -> autoDone = true)                      // hand over to TeleOp
        );
    }

    // =====================================================================
    // TELEOP (from TeleOpV5)
    // =====================================================================

    // ---- TeleOp tuning (same values as TeleOpV5) ----
    private static final double SPEED_SCALE = 1.0;
    private static final double SLOW_MODE_SCALE = 0.4;         // drive speed while slow mode is on (B toggles)
    private static final double STICK_DEADBAND = 0.05;         // ignore stick/trigger noise
    private static final double WRITE_EPSILON = 0.01;          // smaller power changes are not sent to the motor

    private static final double SHOOTER_BOOST_SECONDS = 0.21;  // full power kick when the trigger is first pressed
    private static final double SHOOTER_BOOST_POWER = 1.0;
    private static final double SHOOTER_HOLD_MAX = 0.5;        // trigger past this = full target speed after the boost
    private static final double SHOOTER_HIGH_TPS = 1500;       // TUNE: far shots (Y toggles)
    private static final double SHOOTER_LOW_TPS = 900;         // TUNE: near shots
    private static final boolean SHOOTER_LIVE_TUNING = true;   // D-pad tunes P/F; set false for matches
    private static final double[] TUNING_STEPS = {10.0, 1.0, 0.1, 0.01, 0.001};


    private static final double SIDE_SERVO_OPEN = 1.0;
    private static final double SIDE_SERVO_CLOSED = 0.0;
    private static final double SIDE_SERVO_CENTER = 0.5;

    private static final int TELEMETRY_EVERY_N_LOOPS = 10;

    private final ElapsedTime runtime = new ElapsedTime();

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;

    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean wasTriggerPressed = false;
    private boolean slowMode = false;
    private boolean wasBPressed = false;
    private int stepIndex = 1;                 // tuning step starts at 1.0
    private boolean highSpeed = true;
    private boolean lastY, lastX, lastUp, lastDown, lastLeft, lastRight;
    private boolean windmillArmed = false;   // A must be released once after the transition before it feeds

    private Servo leftServo = null;
    private Servo rightServo = null;

    private double lastLF = 0, lastRF = 0, lastLB = 0, lastRB = 0;
    private double lastIntake = 0, lastShooter = 0;   // lastShooter is a velocity (tps) when lastShooterVelocity
    private boolean lastShooterVelocity = false;
    private double lastLServo = -1, lastRServo = -1;

    private int loopCounter = 0;

    /** Switches every mechanism from auto settings to the TeleOpV5 settings. */
    private void initTeleOp() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftfront");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightfront");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftback");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightback");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Stop whatever power the follower left on the wheels, and make sure the
        // drive is open-loop no matter what mode auto left it in
        for (DcMotor m : new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        lastLF = lastRF = lastLB = lastRB = 0;

        // TeleOp keeps the shooter on the same software PIDF velocity control as auto so
        // shots stay the same as the battery drains. The intake keeps the same FORWARD direction as auto.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // stops fast on release instead of coasting
        shooterTargetTps = 0;
        writeShooterPower(0.0);
        intake.setPower(0);
        lastShooter = lastIntake = 0;
        lastShooterVelocity = false;

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");

        wasTriggerPressed = false;
        boostTimer.reset();
        runtime.reset();
        warnedLate = false;
        warnedFinal = false;
    }

    /** Ends AUTO: cancels the routine and stops every mechanism and the drivetrain. */
    private void endAuto() {
        Scheduler.reset();      // cancel anything still running from auto
        follower.stop();        // stop path following and drive powers
        stopLauncher();
        intakeOff();
        // Bulk caching stays on (MANUAL) for TeleOp; teleOpLoop() clears the cache every loop
    }

    /** Rumbles gamepad1 at 0:30 and 0:10 left in TeleOp. */
    private void updateEndgameWarnings(double remaining) {
        if (!warnedLate && remaining <= WARN_SECONDS) {
            gamepad1.rumble(500);
            warnedLate = true;
        }
        if (!warnedFinal && remaining <= FINAL_SECONDS) {
            gamepad1.rumbleBlips(3);
            warnedFinal = true;
        }
    }

    /** Stops every motor at the end of the match. */
    private void stopEverything() {
        if (leftFrontDrive != null) {
            leftFrontDrive.setPower(0);
            rightFrontDrive.setPower(0);
            leftBackDrive.setPower(0);
            rightBackDrive.setPower(0);
        } else {
            follower.stop();
        }
        shooter.setPower(0);
        intakeOff();
        setWindmill(WINDMILL_STOP);
    }

    @SuppressLint("DefaultLocale")
    private static String clock(double seconds) {
        int s = (int) Math.ceil(Math.max(0, seconds));
        return String.format("%d:%02d", s / 60, s % 60);
    }

    /** One TeleOp loop: read gamepad1, update every mechanism, show telemetry. */
    private void teleOpLoop() {
        loopCounter++;
        for (LynxModule hub : hubs) hub.clearBulkCache();   // fresh hub data, read only if needed
        updateDrive();
        updateIntake();
        updateShooterTuning();
        updateShooter();
        updateServos();
        if (loopCounter % TELEMETRY_EVERY_N_LOOPS == 0) {
            updateTeleOpTelemetry();
        }
    }

    // ---- Drive: robot-centric mecanum ----
    /** Deadband, then square while keeping the sign: finer control at low speed, same top speed. */
    private static double shapeStick(double v) {
        if (Math.abs(v) < STICK_DEADBAND) return 0.0;
        return v * Math.abs(v);
    }

    /**
     * Writes a motor power only when it changed by more than WRITE_EPSILON (saves loop time).
     * Stopping (0) and full power (+/-1) are always sent exactly.
     */
    private static double setPowerIfChanged(DcMotor motor, double power, double last) {
        boolean exactTarget = power == 0.0 || Math.abs(power) >= 1.0;
        if (Math.abs(power - last) > WRITE_EPSILON || (exactTarget && power != last)) {
            motor.setPower(power);
            return power;
        }
        return last;
    }

    private void updateDrive() {
        double drive = shapeStick(-gamepad1.left_stick_y);
        double strafe = shapeStick(gamepad1.left_stick_x);
        double turn = shapeStick(gamepad1.right_stick_x);

        double lfPower = drive + strafe + turn;
        double rfPower = drive - strafe - turn;
        double lbPower = drive - strafe + turn;
        double rbPower = drive + strafe - turn;

        // Scale down together so no wheel is asked for more than 1.0; hold B for slow mode
        double max = Math.max(Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                              Math.max(Math.abs(lbPower), Math.abs(rbPower)));
        // B toggles slow mode on each press (not while held)
        if (gamepad1.b && !wasBPressed) slowMode = !slowMode;
        wasBPressed = gamepad1.b;
        double scale = (max > 1.0 ? 1.0 / max : 1.0) * (slowMode ? SLOW_MODE_SCALE : SPEED_SCALE);

        lastLF = setPowerIfChanged(leftFrontDrive, lfPower * scale, lastLF);
        lastRF = setPowerIfChanged(rightFrontDrive, rfPower * scale, lastRF);
        lastLB = setPowerIfChanged(leftBackDrive, lbPower * scale, lastLB);
        lastRB = setPowerIfChanged(rightBackDrive, rbPower * scale, lastRB);
    }

    // ---- Intake: left trigger, same direction as auto ----
    private void updateIntake() {
        double trigger = gamepad1.left_trigger > STICK_DEADBAND ? gamepad1.left_trigger : 0.0;
        double intakePower = Range.clip(trigger * INTAKE_POWER, -1.0, 1.0);
        lastIntake = setPowerIfChanged(intake, intakePower, lastIntake);
    }

    // ---- Shooter: right trigger ----
    // Press:   full-power boost for SHOOTER_BOOST_SECONDS, then holds a velocity
    //          (trigger past SHOOTER_HOLD_MAX = full HIGH/LOW speed, Y toggles).
    // Release: stops right away (BRAKE mode, no coasting).
    private void updateShooter() {
        if (gamepad1.right_trigger > STICK_DEADBAND) {
            if (!wasTriggerPressed) {
                boostTimer.reset();
                wasTriggerPressed = true;
            }
            if (boostTimer.seconds() < SHOOTER_BOOST_SECONDS) {
                setShooterPower(SHOOTER_BOOST_POWER);
            } else {
                double fraction = Range.clip(gamepad1.right_trigger, 0.0, SHOOTER_HOLD_MAX) / SHOOTER_HOLD_MAX;
                setShooterVelocity(fraction * (highSpeed ? SHOOTER_HIGH_TPS : SHOOTER_LOW_TPS));
            }
        } else {
            wasTriggerPressed = false;
            setShooterPower(0.0);
        }
    }

    private void setShooterPower(double power) {
        writeShooterPower(power);
        lastShooter = power;
        lastShooterVelocity = false;
    }

    /** Runs the software PIDF every loop (shared with auto). */
    private void setShooterVelocity(double tps) {
        runShooterVelocity(tps);
        lastShooter = tps;
        lastShooterVelocity = true;
    }

    /**
     * Y toggles HIGH/LOW speed. With SHOOTER_LIVE_TUNING, the D-pad changes P (up/down) and
     * F (right/left) by the current step, and Back cycles the step. One change per press.
     */
    private void updateShooterTuning() {
        boolean y = gamepad1.y, x = gamepad1.back;  // Back cycles the step (X is windmill reverse)
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

        if (y && !lastY) highSpeed = !highSpeed;
        if (SHOOTER_LIVE_TUNING) {
            double step = TUNING_STEPS[stepIndex];
            if (x && !lastX) stepIndex = (stepIndex + 1) % TUNING_STEPS.length;
            if (up && !lastUp) shooterP += step;
            if (down && !lastDown) shooterP = Math.max(0.0, shooterP - step);
            if (right && !lastRight) shooterF += step;
            if (left && !lastLeft) shooterF = Math.max(0.0, shooterF - step);
        }
        lastY = y; lastX = x; lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
    }

    // ---- Servos: bumpers move the side servos, A feeds the windmill ----
    private void updateServos() {
        double targetLServo;
        double targetRServo;

        if (gamepad1.right_bumper) {
            targetLServo = SIDE_SERVO_OPEN;
            targetRServo = SIDE_SERVO_CLOSED;
        } else if (gamepad1.left_bumper) {
            targetLServo = SIDE_SERVO_CLOSED;
            targetRServo = SIDE_SERVO_OPEN;
        } else {
            targetLServo = SIDE_SERVO_CENTER;
            targetRServo = SIDE_SERVO_CENTER;
        }

        if (targetLServo != lastLServo) { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
        if (targetRServo != lastRServo) { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }

        // Windmill is its own control: hold A to feed (independent of the shooter).
        // The A press that skips the transition does not count until A is released once.
        if (!gamepad1.a) windmillArmed = true;
        if (windmillArmed && gamepad1.a) setWindmill(WINDMILL_FEED);
        else if (gamepad1.x) setWindmill(WINDMILL_REVERSE);   // hold X to run the windmill backwards
        else setWindmill(WINDMILL_STOP);
    }

    @SuppressLint("DefaultLocale")
    private void updateTeleOpTelemetry() {
        telemetry.addData("Phase", "TELEOP");
        telemetry.addData("Time left", clock(TELEOP_SECONDS - runtime.seconds()));

        telemetry.addData("Shooter", "%s%s",
                lastShooterVelocity ? String.format("target %.0f tps", lastShooter)
                                    : String.format("power %.2f", lastShooter),
                wasTriggerPressed && boostTimer.seconds() < SHOOTER_BOOST_SECONDS ? " (boost)" : "");
        double measured = shooterTps();
        telemetry.addData("Shooter tps", "%.0f (power %.2f)", measured, shooterPowerOut);
        telemetry.addData("Shooter speed (Y)", highSpeed ? "HIGH %.0f" : "LOW %.0f",
                highSpeed ? SHOOTER_HIGH_TPS : SHOOTER_LOW_TPS);
        if (lastShooterVelocity) telemetry.addData("Shooter error", "%.0f", lastShooter - measured);
        telemetry.addData("PIDF", "P %.3f  F %.3f  step %s (X)%s", shooterP, shooterF,
                TUNING_STEPS[stepIndex], SHOOTER_LIVE_TUNING ? "" : " [tuning off]");
        telemetry.addData("Slow mode", slowMode ? "ON (B to turn off)" : "off");
        telemetry.addData("Intake", "%.2f", lastIntake);

        telemetry.addData("Windmill servo", "%.2f", lastWindmill);
        telemetry.addData("Left servo", "%.2f", lastLServo);
        telemetry.addData("Right servo", "%.2f", lastRServo);

        telemetry.addData("Left front wheel", "%.2f", lastLF);
        telemetry.addData("Left back wheel", "%.2f", lastLB);
        telemetry.addData("Right front wheel", "%.2f", lastRF);
        telemetry.addData("Right back wheel", "%.2f", lastRB);
        telemetry.update();
    }

    // =====================================================================
    // MAIN
    // =====================================================================

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Bulk reads: every hub read in a loop comes from one cached read per hub
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        initMechanisms();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Build every path and command during INIT so nothing is computed after START
        Command auto = autoRoutine();

        telemetry.addData("Alliance", "RED");
        telemetry.addData("Status", "Ready - 0:30 auto, 0:08 transition, 2:00 TeleOp");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // ---- Phase 1: AUTO (30 s, hard limit) ----
        matchTimer.reset();
        schedule(auto);

        int autoLoops = 0;
        while (opModeIsActive() && !autoDone && !gamepad1.back
                && matchTimer.seconds() < AUTO_SECONDS) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            Scheduler.execute();
            updateLauncher();

            // Telemetry is slow; only send it every few loops so the follower updates faster
            if (++autoLoops % AUTO_TELEMETRY_EVERY_N_LOOPS == 0) {
                telemetry.addData("Phase", "AUTO (BACK to skip)");
                telemetry.addData("Time left", clock(AUTO_SECONDS - matchTimer.seconds()));
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("shooter tps", "%.0f / %.0f", shooterTps(), SHOOTER_TARGET_TPS);
                telemetry.addData("feeding", lastWindmill == WINDMILL_FEED);
                telemetry.update();
            }
        }
        endAuto();

        // ---- Phase 2: TRANSITION (8 s, robot stopped) ----
        // Drivers pick up the controllers. Releasing BACK first stops a held BACK
        // or A from carrying over.
        matchTimer.reset();
        while (opModeIsActive() && matchTimer.seconds() < TRANSITION_SECONDS) {
            if (gamepad1.a && !gamepad1.back) break;
            telemetry.addData("Phase", "TRANSITION - robot stopped");
            telemetry.addData("TeleOp starts in", clock(TRANSITION_SECONDS - matchTimer.seconds()));
            telemetry.addData("", "Press A to start TeleOp now");
            telemetry.update();
            idle();
        }

        // ---- Phase 3: TELEOP (2:00) ----
        if (opModeIsActive()) {
            initTeleOp();
            gamepad1.rumble(250);   // tell the driver they have control
        }

        while (opModeIsActive() && runtime.seconds() < TELEOP_SECONDS) {
            updateEndgameWarnings(TELEOP_SECONDS - runtime.seconds());
            teleOpLoop();
        }

        stopEverything();
        telemetry.addData("Phase", "MATCH OVER");
        telemetry.update();
    }
}
