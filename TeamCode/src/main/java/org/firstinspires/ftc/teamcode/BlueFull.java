package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * PedroBlue + TeleOpV5 in one OpMode.
 *
 * Follows the BIOBUZZ match timing:
 *   AUTO        0:30  runs the BLUE "Flower" routine from PedroBlue. Hard-stopped at 30 s.
 *   TRANSITION  0:08  robot is fully stopped. Press gamepad1 A to start TeleOp
 *                     (or it starts on its own when the 8 s run out).
 *   TELEOP      2:00  Everything+V5 gamepad control, with a countdown and rumbles.
 *                     Every motor is stopped when the 2:00 is over.
 *
 * gamepad1 BACK during AUTO skips straight to the transition (for practice).
 */
@TeleOp(name = "Blue Auto + TeleOp", group = "Linear Opmode")
public class BlueFull extends LinearOpMode {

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
    // AUTO (from PedroBlue)
    // =====================================================================

    // ---- Tune these on the real field ----
    private static final double LAUNCH_MS = 2500;  // feed window: time to launch 4 POLLEN
    private static final double SHOVEL_MS = 1500;  // time for the shovel to empty the FLOWER
    private static final double INTAKE_MS = 1000;  // extra time to finish intaking

    private static final String SHOOTER_NAME = "shooter";
    private static final String WINDMILL_NAME = "servo_3";
    private static final String INTAKE_NAME = "intake";

    private static final double SHOOTER_TARGET_TPS = 1200;   // TUNE: ticks/sec that scores from 30 in.
    private static final double SHOOTER_TOLERANCE_TPS = 60;  // feed only within this of target
    private static final double WINDMILL_FEED = 0.0;         // full speed (servo positions are 0.0-1.0)
    private static final double WINDMILL_STOP = 0.5;         // centre = stopped for a continuous servo
    private static final double INTAKE_POWER = 1.0;          // make negative if it spits balls out

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private DcMotorEx shooter;
    private Servo windmill;
    private DcMotor intake;
    private boolean feedRequested = false;
    private double lastWindmill = -1;
    private boolean autoDone = false;

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(108, 136, 270);               // back bumper on the wall
    private final Pose firstLaunch = poseFactory.of(86, 124, 270);          // TUNE: facing the rear CELL
    private final Pose wallFlower = poseFactory.of(124, 96, 0);             // facing the alliance-wall FLOWER
    private final Pose wallIntake = poseFactory.of(131, 96, 0);             // 7 in. closer
    private final Pose secondLaunchControl = poseFactory.of(126, 44, 180);  // bends the path around the HIVE
    private final Pose secondLaunch = poseFactory.of(86, 22, 90);           // TUNE: facing the audience-side CELL
    private final Pose secondFlower = poseFactory.of(97.5, 20, 270);        // facing the audience-wall FLOWER
    private final Pose secondIntake = poseFactory.of(97.5, 13, 270);        // 7 in. closer
    private final Pose park = poseFactory.of(130, 36, 90);                  // partly inside the LOADING ZONE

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
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);             // velocity control (needs encoder cable!)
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
    // 2. startFeeding()   asks for POLLEN to be fed
    // 3. updateLauncher() every loop: windmill turns only while the flywheel is at speed
    // 4. stopLauncher()   windmill and flywheel off

    private void spinUp() {
        shooter.setVelocity(SHOOTER_TARGET_TPS);
    }

    private boolean shooterAtSpeed() {
        return Math.abs(shooter.getVelocity() - SHOOTER_TARGET_TPS) <= SHOOTER_TOLERANCE_TPS;
    }

    private void startFeeding() {
        feedRequested = true;
    }

    private void stopLauncher() {
        feedRequested = false;
        setWindmill(WINDMILL_STOP);
        shooter.setVelocity(0);
    }

    private void updateLauncher() {
        setWindmill(feedRequested && shooterAtSpeed() ? WINDMILL_FEED : WINDMILL_STOP);
    }

    // ---- Intake ----
    private void intakeOn() { intake.setPower(INTAKE_POWER); }
    private void intakeOff() { intake.setPower(0); }

    // ---- Shovel: replace the bodies with your own code ----
    private void shovelDown() { /* TODO: shovel to the "knock pollen out" position */ }
    private void shovelUp() { /* TODO: shovel back to stowed */ }

    // ---- Routine ----
    private Command driveAndLaunch(Path path) {
        return sequential(
                instant(this::spinUp),          // spin up while driving
                follow(follower, path),
                instant(this::intakeOff),
                instant(this::startFeeding),
                waitMs(LAUNCH_MS),
                instant(this::stopLauncher)
        );
    }

    private Command collectFlower(Path approach, Path creep) {
        return sequential(
                follow(follower, approach),
                instant(this::shovelDown),
                waitMs(SHOVEL_MS),
                instant(this::intakeOn),
                follow(follower, creep),
                waitMs(INTAKE_MS),
                instant(this::shovelUp)
        );
    }

    private Command autoRoutine() {
        return sequential(
                driveAndLaunch(toFirstLaunch()),                    // preloads -> TIP 1
                collectFlower(toWallFlower(), intakeWallFlower()),
                driveAndLaunch(toSecondLaunch()),                   // 4 into the other CELL
                collectFlower(toSecondFlower(), intakeSecondFlower()),
                driveAndLaunch(backToSecondLaunch()),               // 8 in that CELL -> TIP 2
                follow(follower, parkPath()),
                instant(() -> autoDone = true)                      // hand over to TeleOp
        );
    }

    // =====================================================================
    // TELEOP (from TeleOpV5)
    // =====================================================================

    private final ElapsedTime runtime = new ElapsedTime();

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;

    private final ElapsedTime brakeTimer = new ElapsedTime();
    private boolean wasTriggerPressed = false;
    private final ElapsedTime boostTimer = new ElapsedTime();

    private Servo leftServo = null;
    private Servo rightServo = null;

    private static final double SPEED_SCALE = 1.0;

    private double lastLF = 0, lastRF = 0, lastLB = 0, lastRB = 0;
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

        // Stop whatever power the follower left on the wheels
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
        lastLF = lastRF = lastLB = lastRB = 0;

        // TeleOp drives the shooter open-loop. The intake keeps the same FORWARD
        // direction as auto.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setPower(0);

        leftServo = hardwareMap.get(Servo.class, "servo_1");
        rightServo = hardwareMap.get(Servo.class, "servo_2");

        wasTriggerPressed = false;
        brakeTimer.reset();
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

    private static String clock(double seconds) {
        int s = (int) Math.ceil(Math.max(0, seconds));
        return String.format("%d:%02d", s / 60, s % 60);
    }

    private void teleOpLoop() {
        loopCounter++;

        double drive = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        double lfPower = drive + strafe + turn;
        double rfPower = drive - strafe - turn;
        double lbPower = drive - strafe + turn;
        double rbPower = drive + strafe - turn;

        double max = Math.max(Math.abs(lfPower), Math.abs(rfPower));
        max = Math.max(max, Math.abs(lbPower));
        max = Math.max(max, Math.abs(rbPower));

        if (max > 1.0) {
            lfPower /= max; rfPower /= max; lbPower /= max; rbPower /= max;
        }

        lfPower *= SPEED_SCALE; rfPower *= SPEED_SCALE; lbPower *= SPEED_SCALE; rbPower *= SPEED_SCALE;

        if (lfPower != lastLF) { leftFrontDrive.setPower(lfPower); lastLF = lfPower; }
        if (rfPower != lastRF) { rightFrontDrive.setPower(rfPower); lastRF = rfPower; }
        if (lbPower != lastLB) { leftBackDrive.setPower(lbPower); lastLB = lbPower; }
        if (rbPower != lastRB) { rightBackDrive.setPower(rbPower); lastRB = rbPower; }

        // Same direction as auto: positive power = intake forward
        double intakePower = Range.clip(gamepad1.left_trigger * INTAKE_POWER, -1.0, 1.0);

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

            if (brakeTimer.seconds() < 0.20) {
                shooterPower = -1.0;
            } else {
                shooterPower = 0.0;
            }
        }
        intake.setPower(intakePower);
        shooter.setPower(shooterPower);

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

        // Servo positions only go 0.0-1.0 (the old -1.0 was silently clipped to 0.0)
        double targetWServo = gamepad1.right_trigger > 0.5 ? WINDMILL_FEED : WINDMILL_STOP;

        if (targetLServo != lastLServo) { leftServo.setPosition(targetLServo); lastLServo = targetLServo; }
        if (targetRServo != lastRServo) { rightServo.setPosition(targetRServo); lastRServo = targetRServo; }
        setWindmill(targetWServo);

        if (loopCounter % 10 == 0) {
            telemetry.addData("Phase", "TELEOP");
            telemetry.addData("Time left", clock(TELEOP_SECONDS - runtime.seconds()));
            telemetry.addData("Windmill servo", "%.2f", lastWindmill);
            telemetry.addData("Left servo", "%.2f", lastLServo);
            telemetry.addData("Right servo", "%.2f", lastRServo);

            telemetry.addData("Left front wheel", "%.2f", lastLF);
            telemetry.addData("Left back wheel", "%.2f", lastLB);
            telemetry.addData("Right front wheel", "%.2f", lastRF);
            telemetry.addData("Right back wheel", "%.2f", lastRB);
            telemetry.update();
        }
    }

    // =====================================================================
    // MAIN
    // =====================================================================

    @Override
    public void runOpMode() {
        Scheduler.reset();
        initMechanisms();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addData("Alliance", "BLUE");
        telemetry.addData("Status", "Ready - 0:30 auto, 0:08 transition, 2:00 TeleOp");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // ---- Phase 1: AUTO (30 s, hard limit) ----
        matchTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive() && !autoDone && !gamepad1.back
                && matchTimer.seconds() < AUTO_SECONDS) {
            follower.update();
            Scheduler.execute();
            updateLauncher();

            telemetry.addData("Phase", "AUTO (BACK to skip)");
            telemetry.addData("Time left", clock(AUTO_SECONDS - matchTimer.seconds()));
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter tps", "%.0f / %.0f", shooter.getVelocity(), SHOOTER_TARGET_TPS);
            telemetry.addData("feeding", feedRequested && shooterAtSpeed());
            telemetry.update();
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
