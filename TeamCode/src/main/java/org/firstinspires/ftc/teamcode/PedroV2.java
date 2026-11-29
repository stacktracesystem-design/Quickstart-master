package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Drives one counter-clockwise circle around the field center.
 *
 * Why 4 quarter-arcs instead of one big curve:
 *  - A path whose start and end are the same point is "already finished" the moment it begins
 *    (follow() ends when follower.atParametricEnd() is true), so the robot never moves.
 *  - A single Bezier with many control points does not pass through those points; it gets
 *    pulled far inside them, so it would not look like a circle anyway.
 * Each quarter is a cubic Bezier using the standard circle constant (0.5523 * radius),
 * which is within ~0.03% of a true circle. Paths.path(...) chains them so the robot does not stop between quarters.
 */
@Autonomous(name = "Pedro V2", group = "Autonomous")
public class PedroV2 extends LinearOpMode {

    // ---- Circle setup (inches). Field is 144 x 144. ----
    static final double CX = 72;      // circle center x
    static final double CY = 72;      // circle center y
    static final double R  = 52;      // radius: keeps an 18" robot ~11" from every wall
    static final double K  = 0.5523 * R; // Bezier handle length for a quarter circle

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start at the bottom of the circle facing +x (the direction of travel).
    private final Pose start  = poseFactory.of(CX,     CY - R, 0);
    private final Pose right  = poseFactory.of(CX + R, CY,     0);
    private final Pose top    = poseFactory.of(CX,     CY + R, 0);
    private final Pose left   = poseFactory.of(CX - R, CY,     0);

    public Command autoRoutine() {
        return sequential(
                follow(follower, circle())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Place robot at (" + CX + ", " + (CY - R) + ") facing +x, then press Start.");
        telemetry.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("busy", follower.isBusy());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path circle() {
        Path q1 = Paths.curve(start,
                poseFactory.of(CX + K, CY - R, 0),
                poseFactory.of(CX + R, CY - K, 0),
                right).tangent();
        Path q2 = Paths.curve(right,
                poseFactory.of(CX + R, CY + K, 0),
                poseFactory.of(CX + K, CY + R, 0),
                top).tangent();
        Path q3 = Paths.curve(top,
                poseFactory.of(CX - K, CY + R, 0),
                poseFactory.of(CX - R, CY + K, 0),
                left).tangent();
        Path q4 = Paths.curve(left,
                poseFactory.of(CX - R, CY - K, 0),
                poseFactory.of(CX - K, CY - R, 0),
                start).tangent();
        return Paths.path(q1, q2, q3, q4);
    }
}
