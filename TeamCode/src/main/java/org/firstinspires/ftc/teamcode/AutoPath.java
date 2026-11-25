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

    private final Pose start = poseFactory.of(132.3575, 59.8185, 180);
    private final Pose path1 = poseFactory.of(108.524, 111.4596, 180);
    private final Pose path1Control1 = poseFactory.of(126.537, 112.3227, 0);
    private final Pose point2 = poseFactory.of(57.7942, 115.8137, -179.5515);
    private final Pose point2Control1 = poseFactory.of(77.8972, 115.9711, 0);
    private final Pose point3 = poseFactory.of(19.0394, 83.8185, -106.3178);
    private final Pose point3Control1 = poseFactory.of(25.2925, 105.1777, 0);
    private final Pose point4 = poseFactory.of(21.0673, 31.7699, -71.8794);
    private final Pose point4Control1 = poseFactory.of(12.6555, 57.4746, 0);
    private final Pose point5 = poseFactory.of(71.5386, 26.5876, 18.015);
    private final Pose point5Control1 = poseFactory.of(34.2463, 14.4598, 0);
    private final Pose point6 = poseFactory.of(67.4345, 98.8145, 102.9534);
    private final Pose point6Control1 = poseFactory.of(78.3316, 51.4381, 0);
    private final Pose point7 = poseFactory.of(104.8857, 118.2922, -0.4498);
    private final Pose point7Control1 = poseFactory.of(55.6712, 118.6786, 0);
    private final Pose point8 = poseFactory.of(115.2504, 57.9068, -111.7769);
    private final Pose point8Control1 = poseFactory.of(141.5, 123.6124, 0);
    private final Pose point9 = poseFactory.of(92.4413, 29.419, 173.1721);
    private final Pose point9Control1 = poseFactory.of(106.8903, 27.689, 0);
    private final Pose point10 = poseFactory.of(54.8492, 19.7391, -49.649);
    private final Pose point10Control1 = poseFactory.of(41.8357, 35.0565, 0);
    private final Pose point11 = poseFactory.of(124.6486, 22.1851, 96.3396);
    private final Pose point11Control1 = poseFactory.of(125.9377, 10.5824, 0);
    private final Pose point12 = poseFactory.of(132.577, 59.4189, 82.6665);
    private final Pose point12Control1 = poseFactory.of(129.1245, 32.5917, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9()),
                follow(follower, path10()),
                follow(follower, path11()),
                follow(follower, path12())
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

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).tangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).tangent();
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).tangent();
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).tangent();
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).tangent();
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).tangent();
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8).tangent();
    }

    public Path path9() {
        return Paths.curve(point8, point9Control1, point9).tangent();
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10).tangent();
    }

    public Path path11() {
        return Paths.curve(point10, point11Control1, point11).tangent();
    }

    public Path path12() {
        return Paths.curve(point11, point12Control1, point12).tangent();
    }
}
