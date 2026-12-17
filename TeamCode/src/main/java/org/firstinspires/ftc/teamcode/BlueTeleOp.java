package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

/**
 * TeleOpCode locked to BLUE. Same controls as TeleOpOnMain:
 *   Left stick CLICK  - auto-drive to REAR_SHOOT
 *   Right stick CLICK - auto-drive to AUDIENCE_SHOOT
 *   Push any stick past 30% to take back control.
 */
@TeleOp(name = "Blue TeleOp", group = "Linear Opmode")
public class BlueTeleOp extends TeleOpOnMain {

    private static final PoseFactory DEG = PoseFactory.degrees();  // same as the autos

    // ---- BLUE stick-click spots (x, y in inches, heading in degrees; Pedro field coordinates) ----
    // Red's spots rotated 180 degrees on the 141.5 in. field (x -> 141.5 - x, y -> 141.5 - y, heading + 180),
    // same as the autos. Measure them in the visualizer and replace these if Blue's field is different.
    public static final Pose REAR_SHOOT     = DEG.of(81.75, 132.75, 270); // LEFT click: mirror of Red's AUDIENCE_SHOOT
    public static final Pose AUDIENCE_SHOOT = DEG.of(80.75, 8.75, 270);   // RIGHT click: mirror of Red's REAR_SHOOT

    @Override
    protected PoseStorage.Alliance fixedAlliance() {
        return PoseStorage.Alliance.BLUE;
    }
}
