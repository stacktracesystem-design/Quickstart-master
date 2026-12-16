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
 * RED park. BluePark rotated 180 degrees about the field centre (x -> 144 - x, y -> 144 - y,
 * heading + 180), the same way BlueAuto / RedAuto mirror each other.
 * Starts on the rear wall at (83.8, 135.7) facing 270 degrees (intake into the field),
 * drives to the front launch spot, then parks at (14.5, 108.2), partly inside the LOADING ZONE.
 * Drive only: no shooter, intake or arms.
 */
@Autonomous(name = "Red Park", group = "Autonomous")
public class RedPark extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(83.7917, 135.7423, 270);
    private final Pose toFrontLaunch = poseFactory.of(47.7152, 111.2593, 90);   // shooter (back) toward the field
    private final Pose point2Start = poseFactory.of(47.7152, 111.2593, 180);
    private final Pose point2 = poseFactory.of(14.0317, 135.1747, 270);
    private final Pose point3 = poseFactory.of(14.5087, 108.1634, 271.0117);     // park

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

        telemetry.addData("Alliance", "RED (park)");
        telemetry.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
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
