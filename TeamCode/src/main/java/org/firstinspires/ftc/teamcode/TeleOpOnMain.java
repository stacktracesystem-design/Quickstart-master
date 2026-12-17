//Everything+ Code V5
package org.firstinspires.ftc.teamcode;

import android.annotation.SuppressLint;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

/*
 * Controls: gamepad 1 and gamepad 2 have the SAME controls, except gamepad 2's left trigger.
 *   (Sticks: whichever gamepad is pushing drives; gamepad 1 wins if both are. Buttons: either one.
 *    Right trigger: the harder-pressed one.)
 *   Left stick       - drive / strafe
 *   Right stick X    - turn
 *   B (press)        - toggle slow mode for lining up shots
 *   Left trigger     - GAMEPAD 1: intake
 *                      GAMEPAD 2: intake in reverse (spits balls out; overrides gamepad 1)
 *   Right trigger    - shooter only (short full-power boost, then holds a velocity scaled by the trigger)
 *   A (hold)         - windmill (feeds POLLEN into the shooter), separate from the shooter
 *   X (hold)         - windmill reversed (backs POLLEN out)
 *   Right bumper     - left servo 1.0 / right servo 0.0
 *   Left bumper      - left servo 0.0 / right servo 1.0
 *   Left stick CLICK  - auto-drive to the REAR-side shooting spot (your alliance)
 *   Right stick CLICK - auto-drive to the AUDIENCE-side shooting spot (your alliance)
 *                       Holds the spot when it gets there. Push any stick past 30% to take back control.
 *   Sticks released  - wheels BRAKE; once the robot has nearly stopped, Pedro holds that exact spot and
 *                      heading (pushes back if bumped). Touch any stick to drive again. (Needs the Pinpoint.)
 * INIT only: X = BLUE, B = RED (the alliance is set automatically if an auto ran first),
 *            Y = robot is on its alliance's Flower-auto start spot (sets the position for practice)
 *            No auto and no Y: the position starts at the alliance's auto start spot (never 0,0)
 *
 * "Red TeleOp" (RedTeleOp.java) and "Blue TeleOp" (BlueTeleOp.java) are this same TeleOp locked to one
 * alliance (X/B do nothing in INIT). The stick-click shooting spots for each alliance live in those files.
 */
@TeleOp(name = "TeleOpCode", group = "Linear Opmode")
public class TeleOpOnMain extends LinearOpMode {

    // ---- Tuning constants ----
    private static final double SPEED_SCALE = 1.0;
    private static final double SLOW_MODE_SCALE = 0.4;     // drive speed while slow mode is on (B toggles)

    private static final double TRIGGER_DEADBAND = 0.05;   // ignore stick/trigger noise
    private static final double WRITE_EPSILON = 0.01;      // smaller power changes are not sent to the motor

    private static final double SHOOTER_BOOST_POWER = 1.0;
    private static final double SHOOTER_BOOST_TIME = 0.21; // seconds of full power on press
    private static final double SHOOTER_MAX_HOLD_POWER = 0.5; // trigger past this = full target velocity
    private static final double SHOOTER_TARGET_TPS = 1450; // TUNE: shooter speed, ticks/sec at full trigger (autos still use 1200)
    // The shooter encoder counts opposite to motor power (reads about -2560 at full power), so the hub's
    // built-in velocity PID just runs full power. We flip the reading and run our own controller instead.
    private static final double SHOOTER_ENCODER_SIGN = -1.0; // set to +1 if the motor wires get fixed

    // ---- Shooter PIDF (from PIDFv2) ----
    // Same units as PIDFv2 / the SDK:  power = (F * target + P * (target - measured)) / 32767
    // Tune by changing the numbers here (telemetry shows the speed error while shooting).
    private static final double SHOOTER_P = 76.545;          // TUNE: starts equal to the old 0.001 power per tps
    private static final double SHOOTER_F = 12.6;            // TUNE: 32767 / 2560 (measured max tps)

    private static final double SERVO_CENTER = 0.5;
    private static final double WINDMILL_ACTIVE = 0.0;     // servo range is 0..1 (was -1.0, which the SDK clips to 0)
    private static final double WINDMILL_REST = 0.5;
    private static final double WINDMILL_REVERSE = 1.0;    // full speed the other way (hold X)

    private static final int TELEMETRY_EVERY_N_LOOPS = 10;

    private static final PoseFactory DEG = PoseFactory.degrees();  // same as the autos
    // ---- Auto-drive shooting spots ----
    // Set in RedTeleOp.java (RED: REAR_SHOOT / AUDIENCE_SHOOT) and BlueTeleOp.java (BLUE: same names).
    // Same start spots as RedAuto / BlueAuto (used by Y in INIT)
    private static final Pose RED_START  = DEG.of(36, 8, 90);
    private static final Pose BLUE_START = DEG.of(105.5, 133.5, 270);
    private static final double AUTO_DRIVE_CANCEL = 0.3; // stick push that takes back control (clicks nudge sticks a little)

    // ---- Hold position when the sticks are released (stops drift / getting pushed) ----
    private static final boolean HOLD_ON_RELEASE = true;          // false = plain BRAKE only
    private static final double HOLD_SETTLE_SPEED = 3.0;           // in/s: lock the spot once slower than this...
    private static final double HOLD_SETTLE_TURN = Math.toRadians(20); // ...and turning slower than this (rad/s)

    // ---- Hardware ----
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo leftServo, rightServo, windmillServo;
    private List<LynxModule> hubs;
    // Pedro follower: reads the Pinpoint for live coordinates, and drives ONLY during auto-drive or the
    // release-hold. (follower.update() sends 0 power when idle, so it is only called during those.)
    private Follower follower;
    private PoseStorage.Alliance alliance = PoseStorage.alliance;  // from the last auto, if one ran
    private String poseSource = "Pinpoint only (press Y on the start spot, or run an auto first)";

    /** RedTeleOp / BlueTeleOp lock the alliance here. null (TeleOpCode) = pick with X / B in INIT. */
    protected PoseStorage.Alliance fixedAlliance() {
        return null;
    }

    private enum AutoSpot { NONE, REAR, AUDIENCE }
    private AutoSpot autoSpot = AutoSpot.NONE;
    private Pose autoTarget;
    private boolean lastLeftClick = false, lastRightClick = false;
    private boolean releaseHold = false;   // Pedro is holding the spot where the driver let go
    private boolean poseFresh = false;     // odometry already read this loop

    // ---- State ----
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime boostTimer = new ElapsedTime();
    private boolean wasShooterPressed = false;
    private boolean slowMode = false;
    private boolean wasBPressed = false;


    // Cached outputs: only send hardware writes when a value changes (saves loop time)
    private double lastLF = Double.NaN, lastRF = Double.NaN, lastLB = Double.NaN, lastRB = Double.NaN;
    private double lastIntake = Double.NaN;
    private double lastShooter = Double.NaN;      // power, or velocity (tps) when lastShooterVelocity
    private boolean lastShooterVelocity = false;
    private double lastShooterPower = Double.NaN; // power actually sent while in velocity mode
    private double lastLServo = Double.NaN, lastRServo = Double.NaN, lastWServo = Double.NaN;

    private int loopCounter = 0;

    @Override
    public void runOpMode() {
        initHardware();
        PoseStorage.Alliance fixed = fixedAlliance();
        if (fixed != null) alliance = fixed;

        // Coordinates are always Pedro field coordinates: from the last auto, set with Y, or (if neither)
        // the alliance's auto start spot. Never the Pinpoint's own 0,0 from where the robot was switched on.
        boolean poseSetByDriver = false;            // true once the auto pose or Y set it
        PoseStorage.Alliance assumedStartFor = null; // alliance whose start spot was assumed
        if (follower != null && PoseStorage.lastPose != null) {
            follower.setPose(PoseStorage.lastPose);   // carry on from where the auto ended
            poseSource = "from the last auto";
            poseSetByDriver = true;
        }

        // INIT: pick the alliance, optionally set the start position, and watch live coordinates
        while (opModeInInit()) {
            poseFresh = false;
            if (fixed == null) {
                if (gamepad1.x || gamepad2.x) alliance = PoseStorage.Alliance.BLUE;
                if (gamepad1.b || gamepad2.b) alliance = PoseStorage.Alliance.RED;
            }
            if ((gamepad1.y || gamepad2.y) && follower != null && alliance != null) {
                follower.setPose(alliance == PoseStorage.Alliance.RED ? RED_START : BLUE_START);
                poseSource = "set with Y (robot on the " + alliance + " auto start spot)";
                poseSetByDriver = true;
            }
            if (!poseSetByDriver && follower != null && alliance != null && alliance != assumedStartFor) {
                follower.setPose(alliance == PoseStorage.Alliance.RED ? RED_START : BLUE_START);
                poseSource = "ASSUMED " + alliance + " auto start spot (no auto ran; put the robot there, Y to re-set)";
                assumedStartFor = alliance;
            }
            telemetry.addData("Status", "Ready to start");
            if (fixed != null) {
                telemetry.addData("Alliance", fixed + " (locked by this TeleOp)");
                if (PoseStorage.alliance != null && PoseStorage.alliance != fixed) {
                    telemetry.addData("WARNING", "the last auto was " + PoseStorage.alliance + ": wrong TeleOp picked?");
                }
            } else {
                telemetry.addData("Alliance", alliance == null ? "NOT SET: X = BLUE, B = RED" : alliance + "  (X = BLUE, B = RED)");
            }
            telemetry.addData("Position source", poseSource);
            addPoseTelemetry();
            telemetry.update();
            sleep(50);
        }
        wasBPressed = gamepad1.b || gamepad2.b;   // B picked the alliance in INIT: don't also toggle slow mode at START
        runtime.reset();

        while (opModeIsActive()) {
            loopCounter++;
            // One bulk read per hub per loop, done only if something reads the hub
            for (LynxModule hub : hubs) hub.clearBulkCache();
            poseFresh = false;

            // Auto-drive owns the wheels while it runs; then the release-hold; otherwise the sticks
            if (!updateAutoDrive() && !updateReleaseHold()) updateDrive();
            updateIntake();
            updateShooter();
            updateServos();

            if (loopCounter % TELEMETRY_EVERY_N_LOOPS == 0) {
                updateTelemetry();
            }
        }

        stopAll();
    }

    private void initHardware() {
        // Pedro follower first, so our own motor setup below (directions, BRAKE) has the last word
        try {
            follower = Constants.create(hardwareMap);
        } catch (Exception e) {
            follower = null;   // no Pinpoint configured: TeleOp still drives, just no coordinates / auto-drive
        }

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
        Gamepad g = sticksMoved(gamepad1, TRIGGER_DEADBAND) ? gamepad1 : gamepad2;  // gamepad 1 wins if both push
        double drive = shapeStick(-g.left_stick_y);
        double strafe = shapeStick(g.left_stick_x);
        double turn = shapeStick(g.right_stick_x);

        double lf = drive + strafe + turn;
        double rf = drive - strafe - turn;
        double lb = drive - strafe + turn;
        double rb = drive + strafe - turn;

        // Normalize so no wheel exceeds 1.0 while keeping the ratios
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                                            Math.max(Math.abs(lb), Math.abs(rb))));
        // B toggles slow mode on each press (not while held)
        boolean b = gamepad1.b || gamepad2.b;
        if (b && !wasBPressed) slowMode = !slowMode;
        wasBPressed = b;
        double scale = (slowMode ? SLOW_MODE_SCALE : SPEED_SCALE) / max;

        lastLF = setIfChanged(leftFrontDrive, lf * scale, lastLF);
        lastRF = setIfChanged(rightFrontDrive, rf * scale, lastRF);
        lastLB = setIfChanged(leftBackDrive, lb * scale, lastLB);
        lastRB = setIfChanged(rightBackDrive, rb * scale, lastRB);
    }

    // ---- Auto-drive to a shooting spot ----

    /** Handles the stick clicks. Returns true while auto-drive is controlling the wheels. */
    private boolean updateAutoDrive() {
        boolean leftClick = gamepad1.left_stick_button || gamepad2.left_stick_button;
        boolean rightClick = gamepad1.right_stick_button || gamepad2.right_stick_button;
        if (follower != null && alliance != null) {
            if (leftClick && !lastLeftClick) startAutoDrive(AutoSpot.REAR);
            if (rightClick && !lastRightClick) startAutoDrive(AutoSpot.AUDIENCE);
        }
        lastLeftClick = leftClick;
        lastRightClick = rightClick;

        if (autoSpot == AutoSpot.NONE) return false;

        // Driver takes back control by pushing any stick (ignored while a stick is clicked in)
        boolean sticksMoved = sticksMoved(gamepad1, AUTO_DRIVE_CANCEL) || sticksMoved(gamepad2, AUTO_DRIVE_CANCEL);
        if (sticksMoved && !leftClick && !rightClick) {
            cancelAutoDrive();
            return false;
        }

        follower.update();
        poseFresh = true;
        if (!follower.following() && !follower.holding()) follower.hold(autoTarget);  // arrived: stay on the spot
        return true;
    }

    /**
     * Sticks released: the wheels BRAKE (updateDrive sends 0) until the robot has nearly stopped, then Pedro
     * holds that pose so it can't drift or be pushed. Returns true while Pedro is holding the wheels.
     */
    private boolean updateReleaseHold() {
        if (!HOLD_ON_RELEASE || follower == null) return false;

        boolean sticks = sticksMoved(gamepad1, TRIGGER_DEADBAND) || sticksMoved(gamepad2, TRIGGER_DEADBAND);
        if (sticks) {
            if (releaseHold) endReleaseHold();   // driver is back in control
            return false;
        }

        if (!releaseHold) {
            // Wait until BRAKE has slowed the robot, so the hold doesn't yank it back to where the stick let go
            readPose();
            Velocity v = follower.velocity();
            if (v.linSpeed() > HOLD_SETTLE_SPEED || Math.abs(v.omega) > HOLD_SETTLE_TURN) return false;
            follower.hold(follower.pose());
            releaseHold = true;
        }
        follower.update();
        poseFresh = true;
        return true;
    }

    private void endReleaseHold() {
        follower.stop();
        releaseHold = false;
        handBackWheels();
    }

    /** Pedro stops driving: make sure the wheels BRAKE and the manual drive resends every power. */
    private void handBackWheels() {
        // Pedro's drivetrain can leave the motors in FLOAT; put BRAKE back so releasing the sticks stops the robot
        for (DcMotor m : new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // The power cache doesn't know Pedro changed the wheel powers
        lastLF = lastRF = lastLB = lastRB = Double.NaN;
    }

    /** Reads the Pinpoint at most once per loop. */
    private void readPose() {
        if (!poseFresh) {
            follower.localizer.update();
            poseFresh = true;
        }
    }

    /** True if any driving stick on this gamepad is pushed past the threshold. */
    private static boolean sticksMoved(Gamepad g, double threshold) {
        return Math.abs(g.left_stick_x) > threshold
                || Math.abs(g.left_stick_y) > threshold
                || Math.abs(g.right_stick_x) > threshold;
    }

    private void startAutoDrive(AutoSpot spot) {
        boolean red = alliance == PoseStorage.Alliance.RED;
        autoTarget = spot == AutoSpot.REAR
                ? (red ? RedTeleOp.REAR_SHOOT : BlueTeleOp.REAR_SHOOT)
                : (red ? RedTeleOp.AUDIENCE_SHOOT : BlueTeleOp.AUDIENCE_SHOOT);
        releaseHold = false;   // the auto-drive takes over from any release-hold
        readPose();
        Pose from = follower.pose();
        if (from.distance(autoTarget) < 1.0) {
            follower.hold(autoTarget);   // already there: just square up
        } else {
            follower.follow(Paths.line(from, autoTarget).linear(from, autoTarget));
        }
        autoSpot = spot;
    }

    private void cancelAutoDrive() {
        follower.stop();
        autoSpot = AutoSpot.NONE;
        handBackWheels();
    }

    private void updateIntake() {
        double power;
        if (gamepad2.left_trigger > TRIGGER_DEADBAND) {
            power = gamepad2.left_trigger;           // gamepad 2: intake in reverse (spit out / clear jams), wins over gamepad 1
        } else if (gamepad1.left_trigger > TRIGGER_DEADBAND) {
            power = -gamepad1.left_trigger;          // gamepad 1: intake
        } else {
            power = 0.0;
        }
        lastIntake = setIfChanged(intake, power, lastIntake);
    }

    private void updateShooter() {
        double trigger = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);

        if (trigger > TRIGGER_DEADBAND) {
            if (!wasShooterPressed) {
                boostTimer.reset();
                wasShooterPressed = true;
            }
            if (boostTimer.seconds() < SHOOTER_BOOST_TIME) {
                setShooterPower(SHOOTER_BOOST_POWER);
            } else {
                // Same trigger feel as before: past SHOOTER_MAX_HOLD_POWER is full target velocity
                double fraction = Range.clip(trigger, 0.0, SHOOTER_MAX_HOLD_POWER) / SHOOTER_MAX_HOLD_POWER;
                setShooterVelocity(fraction * SHOOTER_TARGET_TPS);
            }
        } else {
            // Released: stop right away (BRAKE mode stops the flywheel instead of letting it coast)
            wasShooterPressed = false;
            setShooterPower(0.0);
        }
    }

    private void setShooterPower(double power) {
        if (lastShooterVelocity || power != lastShooter) {
            shooter.setPower(power);
            lastShooter = power;
            lastShooterVelocity = false;
        }
    }

    /** Software PIDF (P + F) velocity control, run every loop (encoder sign corrected). */
    private void setShooterVelocity(double tps) {
        double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
        double power = (SHOOTER_F * tps + SHOOTER_P * (tps - measured)) / 32767.0;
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
        if (gamepad1.right_bumper || gamepad2.right_bumper) {
            targetL = 1.0;
            targetR = 0.0;
        } else if (gamepad1.left_bumper || gamepad2.left_bumper) {
            targetL = 0.0;
            targetR = 1.0;
        } else {
            targetL = SERVO_CENTER;
            targetR = SERVO_CENTER;
        }

        // Windmill is its own control: hold A to feed (independent of the shooter)
        double targetW = (gamepad1.a || gamepad2.a) ? WINDMILL_ACTIVE          // A: feed
                : (gamepad1.x || gamepad2.x) ? WINDMILL_REVERSE             // X: run backwards
                : WINDMILL_REST;

        lastLServo = setIfChanged(leftServo, targetL, lastLServo);
        lastRServo = setIfChanged(rightServo, targetR, lastRServo);
        lastWServo = setIfChanged(windmillServo, targetW, lastWServo);
    }

    @SuppressLint("DefaultLocale")
    private void updateTelemetry() {
        telemetry.addData("Run Time", "%.2f s", runtime.seconds());
        addPoseTelemetry();
        telemetry.addData("Auto-drive", autoSpot == AutoSpot.NONE
                ? (alliance == null || follower == null ? "OFF (no alliance / odometry)" : "ready: L-click rear, R-click audience")
                : String.format("%s spot %s (push a stick to cancel)", autoSpot,
                        follower.following() ? "driving" : "holding"));
        if (HOLD_ON_RELEASE) {
            telemetry.addData("Release hold", follower == null ? "OFF (no odometry): BRAKE only"
                    : releaseHold ? "HOLDING spot (touch a stick to drive)" : "ready");
        }
        telemetry.addData("Drive LF/RF", "%.2f / %.2f", lastLF, lastRF);
        telemetry.addData("Drive LB/RB", "%.2f / %.2f", lastLB, lastRB);
        telemetry.addData("Slow mode", slowMode ? "ON (B to turn off)" : "off");
        telemetry.addData("Intake", "%.2f", lastIntake);
        telemetry.addData("Shooter", lastShooterVelocity
                ? String.format("target %.0f tps", lastShooter)
                : String.format("power %.2f", lastShooter));
        double measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
        telemetry.addData("Shooter tps", "%.0f (power %.2f)", measured, lastShooterPower);
        if (lastShooterVelocity) telemetry.addData("Shooter error", "%.0f", lastShooter - measured);
        telemetry.addData("PIDF", "P %.3f  F %.3f", SHOOTER_P, SHOOTER_F);
        telemetry.addData("Servo L/R", "%.2f / %.2f", lastLServo, lastRServo);
        telemetry.addData("Windmill servo", "%.2f", lastWServo);
        telemetry.update();
    }

    /** Live Pedro pose: x / y (field inches) and heading (degrees), same coordinates as the Pedro autos and visualizer. */
    @SuppressLint("DefaultLocale")
    private void addPoseTelemetry() {
        if (follower == null) {
            telemetry.addData("Position", "odometry not found (check \"pinpoint\" in the config)");
            return;
        }
        readPose();   // skipped if auto-drive / release-hold already read it this loop
        Pose p = follower.pose();
        // Exactly Pedro's pose (field inches), heading only converted from radians to degrees like DEG.of()
        telemetry.addData("Position (Pedro)", "x %.2f  y %.2f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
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
