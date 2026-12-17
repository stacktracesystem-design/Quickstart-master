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
    // Measured in the Pedro visualizer. Heading is where the FRONT (intake) points; the shooter is on the back.
    public static final Pose REAR_SHOOT     = DEG.of(83.75, 132.75, 90);  // LEFT click: measured
    public static final Pose AUDIENCE_SHOOT = DEG.of(80.75, 8.75, 270);   // RIGHT click: measured

    @Override
    protected PoseStorage.Alliance fixedAlliance() {
        return PoseStorage.Alliance.BLUE;
    }
}
