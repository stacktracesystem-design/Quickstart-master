package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(36, 8, 90);
    private final Pose toFrontLaunch = poseFactory.of(58, 20, 90);
    private final Pose toWallFlowerStart = poseFactory.of(58, 20, 90);
    private final Pose toWallFlower = poseFactory.of(20, 48, 180);
    private final Pose intakeWallFlower = poseFactory.of(13, 48, 180);
    private final Pose toRearLaunchStart = poseFactory.of(13, 48, 180);
    private final Pose toRearLaunch = poseFactory.of(58, 122, 270);
    private final Pose toRearLaunchControl1 = poseFactory.of(18, 100, 0);
    private final Pose toTopFlowerStart = poseFactory.of(58, 122, 270);
    private final Pose toTopFlower = poseFactory.of(46.5, 124, 90);
    private final Pose intakeTopFlower = poseFactory.of(46.5, 131, 90);
    private final Pose backToRearLaunchStart = poseFactory.of(46.5, 131, 90);
    private final Pose backToRearLaunch = poseFactory.of(58, 122, 270);
    private final Pose park = poseFactory.of(6.7317, 106.8136, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, toFrontLaunch()),
                follow(follower, toWallFlower()),
                follow(follower, intakeWallFlower()),
                follow(follower, toRearLaunch()),
                follow(follower, toTopFlower()),
                follow(follower, intakeTopFlower()),
                follow(follower, backToRearLaunch()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path toFrontLaunch() {
        return Paths.line(start, toFrontLaunch).constant(toFrontLaunch);
    }

    public Path toWallFlower() {
        return Paths.line(toWallFlowerStart, toWallFlower).linear(toWallFlowerStart, toWallFlower);
    }

    public Path intakeWallFlower() {
        return Paths.line(toWallFlower, intakeWallFlower).constant(intakeWallFlower);
    }

    public Path toRearLaunch() {
        return Paths.curve(toRearLaunchStart, toRearLaunchControl1, toRearLaunch).linear(toRearLaunchStart, toRearLaunch);
    }

    public Path toTopFlower() {
        return Paths.line(toTopFlowerStart, toTopFlower).linear(toTopFlowerStart, toTopFlower);
    }

    public Path intakeTopFlower() {
        return Paths.line(toTopFlower, intakeTopFlower).constant(intakeTopFlower);
    }

    public Path backToRearLaunch() {
        return Paths.line(backToRearLaunchStart, backToRearLaunch).linear(backToRearLaunchStart, backToRearLaunch);
    }

    public Path park() {
        return Paths.line(backToRearLaunch, park).constant(park);
    }
}
