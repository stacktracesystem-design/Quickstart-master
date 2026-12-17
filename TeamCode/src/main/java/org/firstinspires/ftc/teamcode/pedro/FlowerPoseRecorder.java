package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Measures where the FLOWERs really are, in the same coordinates BlueAuto / RedAuto use.
 * The motors are never powered (drive motors stay in FLOAT), so you can push the robot by hand.
 *
 *  1. Put the robot exactly on the auto's start spot (same as the auto, back bumper on the wall).
 *  2. INIT this OpMode. Press X for BLUE or B for RED (sets the start pose). Don't press START.
 *  3. Push the robot by hand to where it should be when INTAKING the FLOWER: arms over it,
 *     intake against it, square to the wall.
 *  4. Press A for the alliance-wall FLOWER, or Y for the second FLOWER.
 *  5. Copy the printed lines into the auto (they're also in logcat, tag "FlowerPose").
 *
 * The approach pose is computed as APPROACH_IN straight back from the intake pose, same as the autos.
 */
@TeleOp(name = "FLOWER Pose Recorder", group = "Tuning")
public class FlowerPoseRecorder extends LinearOpMode {

    private static final double APPROACH_IN = 7.0;  // the autos approach 7 in. back from the intake pose

    private final PoseFactory poseFactory = PoseFactory.degrees();
    // Same start poses as the autos. Keep in sync with BlueAuto.start / RedAuto.start.
    private final Pose blueStart = poseFactory.of(105.5, 133.5, 270);
    private final Pose redStart = poseFactory.of(36, 8, 90);

    private Follower follower;
    private String alliance = "not set (X = BLUE, B = RED)";
    private String wallFlowerText = "not recorded (press A)";
    private String secondFlowerText = "not recorded (press Y)";
    private boolean lastA, lastY;

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(blueStart);

        // Everything happens in INIT so the drive motors are never powered
        while (opModeInInit()) {
            follower.update();

            if (gamepad1.x) { follower.setPose(blueStart); alliance = "BLUE"; reset(); }
            if (gamepad1.b) { follower.setPose(redStart); alliance = "RED"; reset(); }

            if (gamepad1.a && !lastA) wallFlowerText = record("wallFlower", "wallIntake");
            if (gamepad1.y && !lastY) secondFlowerText = record("secondFlower", "secondIntake");
            lastA = gamepad1.a;
            lastY = gamepad1.y;

            Pose p = follower.pose();
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Pose now", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), headingDeg(p));
            telemetry.addLine();
            telemetry.addLine("Alliance-wall FLOWER (A):");
            telemetry.addLine(wallFlowerText);
            telemetry.addLine();
            telemetry.addLine("Second FLOWER (Y):");
            telemetry.addLine(secondFlowerText);
            telemetry.addLine();
            telemetry.addLine("Don't press START. Push the robot by hand.");
            telemetry.update();
        }
    }

    private void reset() {
        wallFlowerText = "not recorded (press A)";
        secondFlowerText = "not recorded (press Y)";
    }

    private static double headingDeg(Pose p) {
        double d = Math.toDegrees(p.heading()) % 360;
        return d < 0 ? d + 360 : d;
    }

    /** Builds the two lines to paste into the auto: approach pose and intake pose. */
    private String record(String approachName, String intakeName) {
        Pose p = follower.pose();
        double h = headingDeg(p);
        double ax = p.x() - APPROACH_IN * Math.cos(p.heading());
        double ay = p.y() - APPROACH_IN * Math.sin(p.heading());
        String text = String.format(
                "private final Pose %s = poseFactory.of(%.1f, %.1f, %.0f);\n"
                        + "private final Pose %s = poseFactory.of(%.1f, %.1f, %.0f);",
                approachName, ax, ay, h, intakeName, p.x(), p.y(), h);
        RobotLog.ii("FlowerPose", alliance + "\n" + text);
        return text;
    }
}
