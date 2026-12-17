package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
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

/**
 * BLUE park. Starts on the audience wall at (60.2, 8.3) facing 90 degrees (intake into the field),
 * drives to the front launch spot, then parks at (129.5, 35.8), partly inside the LOADING ZONE.
 * Drive only: no shooter, intake or arms. RedPark is this, rotated 180 degrees about the field centre.
 */
@Autonomous(name = "Blue Park", group = "Autonomous")
public class BluePark extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(60.2083, 8.2577, 90);
    private final Pose toFrontLaunch = poseFactory.of(96.2848, 32.7407, -90);  // shooter (back) toward the field
    private final Pose point2Start = poseFactory.of(96.2848, 32.7407, 0);
    private final Pose point2 = poseFactory.of(129.9683, 8.8253, 90);
    private final Pose point3 = poseFactory.of(129.4913, 35.8366, 91.0117);     // park

    // ---- Paths ----
    public Path toFrontLaunch() {
        return Paths.line(start, toFrontLaunch).constant(toFrontLaunch);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    // ---- Routine ----
    public Command autoRoutine() {
        return sequential(
                follow(follower, toFrontLaunch()),
                follow(follower, path2()),
                follow(follower, path3())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Live coordinates during INIT: check the robot is on the start spot before pressing START.
        // follower.update() only reads the Pinpoint here (no path yet), so the motors stay off.
        while (opModeInInit()) {
            follower.update();
            telemetry.addData("Alliance", "BLUE (park)");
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

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}
