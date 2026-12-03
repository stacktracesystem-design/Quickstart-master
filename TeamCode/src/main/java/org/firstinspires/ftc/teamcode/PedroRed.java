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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED alliance. Start on the audience wall at (36, 8), facing 90 degrees.
 * About 24 s: preloads -> wall FLOWER -> rear launch -> top FLOWER -> rear launch -> park.
 *
 * Fixes vs. previous version:
 *  - windmill (servo_3) is a Servo, same as TeleOp (dual-mode servo in continuous mode)
 *  - windmill feeds the same direction as TeleOp (position 0.0)
 *  - shooter reversed, same as TeleOp
 */
@Autonomous(name = "Red Auto - Flower", group = "Autonomous")
public class PedroRed extends LinearOpMode {

    // ---- Tune these on the real field ----
    private static final double LAUNCH_MS = 2500;  // feed window: time to launch 4 POLLEN
    private static final double SHOVEL_MS = 1500;  // time for the shovel to empty the FLOWER
    private static final double INTAKE_MS = 1000;  // extra time to finish intaking

    private static final String SHOOTER_NAME = "shooter";
    private static final String WINDMILL_NAME = "servo_3";
    private static final String INTAKE_NAME = "intake";

    private static final double SHOOTER_TARGET_TPS = 1200;   // TUNE: ticks/sec that scores from 30 in.
    private static final double SHOOTER_TOLERANCE_TPS = 60;  // feed only within this of target
    private static final double WINDMILL_FEED = 0.0;         // same as TeleOp feed
    private static final double WINDMILL_STOP = 0.5;
    private static final double INTAKE_POWER = 1.0;          // make negative if it spits balls out

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private DcMotorEx shooter;
    private Servo windmill;
    private DcMotor intake;
    private boolean feedRequested = false;
    private double lastWindmill = -1;

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(36, 8, 90);                  // back bumper on the wall
    private final Pose firstLaunch = poseFactory.of(58, 20, 90);            // TUNE: facing the audience-side CELL
    private final Pose wallFlower = poseFactory.of(20, 48, 180);           // facing the alliance-wall FLOWER
    private final Pose wallIntake = poseFactory.of(13, 48, 180);           // 7 in. closer
    private final Pose secondLaunchControl = poseFactory.of(18, 100, 0);    // bends the path around the HIVE
    private final Pose secondLaunch = poseFactory.of(58, 122, 270);          // TUNE: facing the rear CELL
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
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);             // velocity control (needs encoder cable!)
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // let the flywheel coast

        windmill = hardwareMap.get(Servo.class, WINDMILL_NAME);
        setWindmill(WINDMILL_STOP);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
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

        telemetry.addData("Alliance", "RED");
        telemetry.update();

        waitForStart();

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            updateLauncher();

            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter tps", "%.0f / %.0f", shooter.getVelocity(), SHOOTER_TARGET_TPS);
            telemetry.addData("feeding", feedRequested && shooterAtSpeed());
            telemetry.update();
        }

        stopLauncher();
        intakeOff();
    }
}