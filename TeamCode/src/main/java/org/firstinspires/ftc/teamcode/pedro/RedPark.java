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
 * RED park. BluePark rotated 180 degrees about the field centre (x -> 141.5 - x, y -> 141.5 - y,
 * heading + 180; the real field is 141.5 in. wall to wall, per the Pedro visualizer), the same way BlueAuto / RedAuto mirror each other.
 * Starts on the rear wall at (81.3, 133.2) facing 270 degrees (intake into the field),
 * drives to the front launch spot, then parks at (12.0, 105.7), partly inside the LOADING ZONE.
 * Drive only: no shooter, intake or arms.
 */
@Autonomous(name = "Red Park", group = "Autonomous")
public class RedPark extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- Poses (x, y, heading in degrees) ----
    private final Pose start = poseFactory.of(81.2917, 133.2423, 270);
    private final Pose toFrontLaunch = poseFactory.of(45.2152, 108.7593, 90);   // shooter (back) toward the field
    private final Pose point2Start = poseFactory.of(45.2152, 108.7593, 180);
    private final Pose point2 = poseFactory.of(11.5317, 132.6747, 270);
    private final Pose point3 = poseFactory.of(12.0087, 105.6634, 271.0117);     // park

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
            telemetry.addData("Alliance", "RED (park)");
            telemetry.addData("start spot", "x %.1f  y %.1f  h %.0f°", start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("robot now", "x %.1f  y %.1f  h %.1f°", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            PoseStorage.save(PoseStorage.Alliance.RED, follower.pose());   // TeleOpCode continues from here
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
