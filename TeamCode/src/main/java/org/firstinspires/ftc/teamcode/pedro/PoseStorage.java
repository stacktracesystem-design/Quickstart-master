package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

/**
 * Hands the alliance and the robot's last position from an auto to TeleOpCode.
 * Static fields live as long as the Robot Controller app, so this works for
 * auto -> TeleOp in a match. Restarting the app clears it.
 */
public final class PoseStorage {
    public enum Alliance { RED, BLUE }

    public static Alliance alliance = null;   // null = no auto has run since the app started
    public static Pose lastPose = null;

    private PoseStorage() {}

    public static void save(Alliance a, Pose pose) {
        alliance = a;
        lastPose = pose;
    }
}
