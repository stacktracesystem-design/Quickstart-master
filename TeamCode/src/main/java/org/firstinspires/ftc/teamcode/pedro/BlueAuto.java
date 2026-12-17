package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * BLUE alliance. Start on the rear wall at (105.5, 133.5), facing 270 degrees.
 * Same routine as RedAuto, rotated 180 degrees about the field centre. The real field is 141.5 in.
 * wall to wall (Pedro visualizer), so the centre is (70.75, 70.75): x -> 141.5 - x, y -> 141.5 - y.
 * FLOWER poses come straight from the visualizer's FLOWER outlines, intake touching the tip.
 *
 * Fixes vs. previous version:
 *  - windmill (servo_3) is a Servo, same as TeleOp (dual-mode servo in continuous mode)
 *  - windmill feeds the same direction as TeleOp (position 0.0)
 *  - shooter reversed, same as TeleOp
 */
@Autonomous(name = "Blue Auto - Flower", group = "Autonomous")
@SuppressWarnings({"unused", "FieldCanBeLocal"})
public class BlueAuto extends LinearOpMode {

    // ---- Tune these on the real field ----
    private static final double LAUNCH_MS = 2500;  // feed window: time to launch 4 POLLEN
    private static final double ARM_MS = 450;      // TUNE: time for the FLOWER arms to fully lower / raise
    private static final int ARM_SHAKES = 3;       // TUNE: up/down swings at each FLOWER to knock POLLEN out
    private static final double ARM_SHAKE_MS = 150; // TUNE: time per half-swing (keep < ARM_MS so it's a partial lift)
    private static final double INTAKE_MS = 1000;  // extra time to finish intaking

    // FLOWER accuracy: a path counts as "done" when it's ~97% along, not when the robot is on the pose.
    // At the FLOWER the robot holds the exact pose until it's within these, before the arms/intake act.
    private static final double SETTLE_POS_TOL_IN = 0.5;      // TUNE: inches from the target pose
    private static final double SETTLE_HEADING_TOL_DEG = 2.0; // TUNE: degrees from the target heading
    private static final double SETTLE_SPEED_TOL = 1.0;       // TUNE: in/s, robot must be nearly stopped
    private static final double SETTLE_MAX_MS = 750;          // give up and carry on after this (don't stall the auto)

    private static final String SHOOTER_NAME = "shooter";
    private static final String WINDMILL_NAME = "servo_3";
    private static final String INTAKE_NAME = "intake";
    private static final String LEFT_ARM_NAME = "servo_1";   // passive FLOWER arm, left
    private static final String RIGHT_ARM_NAME = "servo_2";  // passive FLOWER arm, right

    // ---- Shooter: same strength and PIDF as TeleOpOnMain (main branch). Keep these in sync. ----
    private static final double SHOOTER_TARGET_TPS = 1200;   // = TeleOp SHOOTER_TARGET_TPS at full trigger
    private static final double SHOOTER_BOOST_POWER = 1.0;   // = TeleOp: full power kick on spin-up
    private static final double SHOOTER_BOOST_TIME = 0.21;   // = TeleOp, seconds
    private static final double SHOOTER_P = 76.545;          // = TeleOp SHOOTER_P
    private static final double SHOOTER_F = 12.6;            // = TeleOp SHOOTER_F (32767 / 2560 measured max tps)
    // The shooter encoder counts opposite to motor power (reads about -2560 at full power), so the hub's
    // built-in velocity PID just runs full power. Same as TeleOp: flip the reading and run our own
    // controller:  power = (F * target + P * (target - measured)) / 32767
    private static final double SHOOTER_ENCODER_SIGN = -1.0; // set to +1 if the encoder wiring gets fixed
    private static final double SHOOTER_TOLERANCE_TPS = 60;  // feed only within this of target
    private static final double WINDMILL_FEED = 0.0;         // same as TeleOp feed
    private static final double WINDMILL_STOP = 0.5;
    private static final double INTAKE_POWER = 1.0;          // make negative if it spits balls out

    // FLOWER arms are continuous-rotation servos, same as TeleOpV6 / AutoCodeV6:
    // 0.5 = stop, and how far they move depends on how long they run (ARM_MS)
    private static final double ARM_STOP = 0.5;
    private static final double LEFT_ARM_DOWN = 1.0;         // TeleOp right bumper
    private static final double RIGHT_ARM_DOWN = 0.0;
    private static final double LEFT_ARM_UP = 0.0;           // TeleOp left bumper
    private static final double RIGHT_ARM_UP = 1.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private DcMotorEx shooter;
    private Servo windmill;
    private DcMotor intake;
    private Servo leftArm;
    private Servo rightArm;
    private boolean feedRequested = false;
    private double shooterTargetTps = 0;   // 0 = shooter off
    private final ElapsedTime boostTimer = new ElapsedTime();
    private double lastWindmill = -1;

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(105.5, 133.5, 270);           // back bumper on the wall
    private final Pose firstLaunch = poseFactory.of(83.5, 121.5, 90);       // TUNE: shooter (back) facing the rear CELL
    private final Pose wallFlower = poseFactory.of(122.7, 94.75, 0);         // facing the alliance-wall FLOWER (visualizer: centre y 94.75, tip x 137.7)
    private final Pose wallIntake = poseFactory.of(129.7, 94.75, 0);         // 7 in. closer: intake touching the FLOWER tip
    private final Pose secondLaunchControl = poseFactory.of(123.5, 41.5, 180); // bends the path around the HIVE
    private final Pose secondLaunch = poseFactory.of(83.5, 19.5, 270);      // TUNE: shooter (back) facing the audience-side CELL
    private final Pose secondFlower = poseFactory.of(94.5, 18.8, 270);      // facing the audience-wall FLOWER (visualizer: centre x 94.5, tip y 3.8)
    private final Pose secondIntake = poseFactory.of(94.5, 11.8, 270);      // 7 in. closer: intake touching the FLOWER tip
    private final Pose park = poseFactory.of(127.5, 33.5, 270);             // partly inside the LOADING ZONE

    // ---- Paths ----
    // The shooter is on the BACK, the intake on the FRONT. Headings are where the FRONT (intake) points,
    // so at launch spots the robot faces AWAY from the CELL. The start faces the other way, so the robot
    // turns 180 degrees gradually while pulling away from the wall (linear, not constant, so it doesn't
    // spin with its back against the wall).
    private Path toFirstLaunch() {
        return Paths.line(start, firstLaunch).linear(start, firstLaunch);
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
        return Paths.line(secondLaunch, park).linear(secondLaunch, park);
    }

    // ---- Hardware ----
    private void initMechanisms() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);          // same as TeleOp
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // encoder still reads; we do the velocity control
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // same as TeleOp: stops fast

        windmill = hardwareMap.get(Servo.class, WINDMILL_NAME);
        setWindmill(WINDMILL_STOP);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        leftArm = hardwareMap.get(Servo.class, LEFT_ARM_NAME);
        rightArm = hardwareMap.get(Servo.class, RIGHT_ARM_NAME);
        armsStop();   // arms start up (stowed) and not moving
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
    // 3. updateLauncher() every loop: boost, then PIDF speed control; the windmill
    //                     turns only while the flywheel is at speed
    // 4. stopLauncher()   windmill and flywheel off

    private void spinUp() {
        shooterTargetTps = SHOOTER_TARGET_TPS;
        boostTimer.reset();
    }

    private double shooterTps() {
        return SHOOTER_ENCODER_SIGN * shooter.getVelocity();
    }

    private boolean shooterAtSpeed() {
        return shooterTargetTps > 0
                && Math.abs(shooterTps() - shooterTargetTps) <= SHOOTER_TOLERANCE_TPS;
    }

    private void startFeeding() {
        feedRequested = true;
    }

    private void stopLauncher() {
        feedRequested = false;
        setWindmill(WINDMILL_STOP);
        shooterTargetTps = 0;
        shooter.setPower(0);
    }

    private void updateLauncher() {
        if (shooterTargetTps > 0) {
            double power;
            if (boostTimer.seconds() < SHOOTER_BOOST_TIME) {
                power = SHOOTER_BOOST_POWER;
            } else {
                power = (SHOOTER_F * shooterTargetTps
                        + SHOOTER_P * (shooterTargetTps - shooterTps())) / 32767.0;
            }
            shooter.setPower(Range.clip(power, 0.0, 1.0));
        }
        setWindmill(feedRequested && shooterAtSpeed() ? WINDMILL_FEED : WINDMILL_STOP);
    }

    // ---- Intake ----
    private void intakeOn() { intake.setPower(INTAKE_POWER); }
    private void intakeOff() { intake.setPower(0); }

    // ---- FLOWER arms: run for ARM_MS, then stop ----
    private void setArms(double left, double right) {
        leftArm.setPosition(left);
        rightArm.setPosition(right);
    }

    private void armsStop() { setArms(ARM_STOP, ARM_STOP); }

    private Command lowerArms() {
        return sequential(
                instant(() -> setArms(LEFT_ARM_DOWN, RIGHT_ARM_DOWN)),
                waitMs(ARM_MS),
                instant(this::armsStop)
        );
    }

    private Command raiseArms() {
        return sequential(
                instant(() -> setArms(LEFT_ARM_UP, RIGHT_ARM_UP)),
                waitMs(ARM_MS),
                instant(this::armsStop)
        );
    }

    // Swing the lowered arms partway up and back down ARM_SHAKES times. Up and down run for the same
    // time, so the arms end where they started (down).
    private Command shakeArms() {
        Command[] steps = new Command[ARM_SHAKES * 4];
        for (int i = 0; i < ARM_SHAKES; i++) {
            steps[i * 4] = instant(() -> setArms(LEFT_ARM_UP, RIGHT_ARM_UP));
            steps[i * 4 + 1] = waitMs(ARM_SHAKE_MS);
            steps[i * 4 + 2] = instant(() -> setArms(LEFT_ARM_DOWN, RIGHT_ARM_DOWN));
            steps[i * 4 + 3] = waitMs(ARM_SHAKE_MS);
        }
        return sequential(sequential(steps), instant(this::armsStop));
    }

    // ---- FLOWER alignment ----
    private double poseError(Pose target) {
        return follower.pose().distance(target);
    }

    private double headingErrorDeg(Pose target) {
        return Math.abs(Math.toDegrees(
                AngleUnit.normalizeRadians(follower.pose().heading() - target.heading())));
    }

    private boolean settledAt(Pose target) {
        return poseError(target) <= SETTLE_POS_TOL_IN
                && headingErrorDeg(target) <= SETTLE_HEADING_TOL_DEG
                && follower.velocity().linSpeed() <= SETTLE_SPEED_TOL;
    }

    // Hold the exact pose until the robot is on it and stopped (or SETTLE_MAX_MS runs out)
    private Command settleAt(Pose target) {
        ElapsedTime timer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    follower.hold(target);
                    timer.reset();
                })
                .setDone(() -> settledAt(target) || timer.milliseconds() >= SETTLE_MAX_MS);
    }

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
                settleAt(approach.endPose()),   // lined up square on the FLOWER before the arms drop
                instant(this::intakeOn),
                lowerArms(),                    // arms down before touching the FLOWER
                follow(follower, creep),
                settleAt(creep.endPose()),      // fully in, centred, and stopped before shaking
                shakeArms(),                    // knock POLLEN out of the FLOWER into the intake
                waitMs(INTAKE_MS),
                raiseArms()                     // arms up before driving away
        );
    }

    private Command autoRoutine() {
        return sequential(
                driveAndLaunch(toFirstLaunch()),                    // preloads -> TIP 1
                collectFlower(toWallFlower(), intakeWallFlower()),
                driveAndLaunch(toSecondLaunch()),                   // 4 into the other CELL
                collectFlower(toSecondFlower(), intakeSecondFlower()),
                driveAndLaunch(backToSecondLaunch()),               // 8 in that CELL -> TIP 2
                follow(follower, parkPath())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        initMechanisms();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Live coordinates during INIT: check the robot is on the start spot before pressing START.
        // follower.update() only reads the Pinpoint here (no path yet), so the motors stay off.
        while (opModeInInit()) {
            follower.update();
            telemetry.addData("Alliance", "BLUE");
            telemetry.addData("start spot", "x %.1f  y %.1f  h %.0f°", start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("robot now", "x %.1f  y %.1f  h %.1f°", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            PoseStorage.save(PoseStorage.Alliance.BLUE, follower.pose());   // TeleOpCode continues from here
            Scheduler.execute();
            updateLauncher();

            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.addData("shooter tps", "%.0f / %.0f", shooterTps(), shooterTargetTps);
            telemetry.addData("feeding", feedRequested && shooterAtSpeed());
            telemetry.update();
        }

        stopLauncher();
        intakeOff();
        armsStop();
    }
}