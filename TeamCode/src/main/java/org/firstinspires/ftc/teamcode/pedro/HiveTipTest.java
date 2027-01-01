package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Watches the red and blue HIVES at the same time and shows when one tips.
 * No buttons: just press START. Gamepad 1 rumbles on each tip. Nothing on the robot moves.
 */
@TeleOp(name = "Hive Tip Test", group = "Vision")
public class HiveTipTest extends OpMode {

    // ---- MEASURE THESE ON YOUR ROBOT ----
    private static final double CAMERA_HEIGHT_IN = 12.0;  // floor to the middle of the lens
    private static final double CAMERA_PITCH_DEG = 20.0;  // 0 = level, + = tilted up

    // ---- Limelight ----
    private static final String LIMELIGHT_NAME = "limelight";
    private static final int PIPELINE = 8;
    private static final long MAX_AGE_MS = 150;

    // ---- One tag on each side of each HIVE (2nd tag of each group of 4) ----
    private static final int RED_AUDIENCE = 35;    // group 34-37
    private static final int RED_FAR = 31;         // group 30-33
    private static final int BLUE_AUDIENCE = 39;   // group 38-41
    private static final int BLUE_FAR = 43;        // group 42-45

    // Estimate. The code corrects it whenever it sees both tags at once.
    private static final double MID_HEIGHT_IN = 38.0;

    private final HiveTipDetector red = new HiveTipDetector(MID_HEIGHT_IN);
    private final HiveTipDetector blue = new HiveTipDetector(MID_HEIGHT_IN);
    private Limelight3A limelight;
    private double lastFrame = -1;
    private double redAudience = Double.NaN, redFar = Double.NaN;
    private double blueAudience = Double.NaN, blueFar = Double.NaN;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
    }

    @Override
    public void init_loop() { loop(); }

    @Override
    public void start() {                                      // keep the positions, count from 0
        red.reset(red.getUp());
        blue.reset(blue.getUp());
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();
        boolean fresh = result != null && result.getStaleness() < MAX_AGE_MS;

        if (fresh && result.getTimestamp() != lastFrame) {      // only use each picture once
            lastFrame = result.getTimestamp();
            redAudience = redFar = blueAudience = blueFar = Double.NaN;   // NaN = not seen
            if (result.isValid()) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    int id = tag.getFiducialId();
                    if (id == RED_AUDIENCE) redAudience = heightOf(tag);
                    if (id == RED_FAR) redFar = heightOf(tag);
                    if (id == BLUE_AUDIENCE) blueAudience = heightOf(tag);
                    if (id == BLUE_FAR) blueFar = heightOf(tag);
                }
            }
            double now = getRuntime();
            if (red.update(now, redAudience, redFar)) {
                gamepad1.rumble(500);
                // RED HIVE TIPPED: put your own action here
            }
            if (blue.update(now, blueAudience, blueFar)) {
                gamepad1.rumble(500);
                // BLUE HIVE TIPPED: put your own action here
            }
        }

        show("RED", red, redAudience, redFar);
        show("BLUE", blue, blueAudience, blueFar);
        if (!fresh) telemetry.addLine("NO CAMERA DATA: check the Limelight");
        telemetry.update();
    }

    private void show(String name, HiveTipDetector hive, double audience, double far) {
        telemetry.addData(name + " tips", hive.getTips());
        telemetry.addData(name + " CELL up", hive.getUp() == null ? "not known yet" : hive.getUp());
        telemetry.addData(name + " tag heights", "audience %s, far %s", text(audience), text(far));
    }

    /** Height of a tag above the floor. Limelight camera space: y = down, z = forward. */
    private double heightOf(LLResultTypes.FiducialResult tag) {
        Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
        if (p.z < 1) return Double.NaN;                         // no 3D data: turn on Full 3D
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        return CAMERA_HEIGHT_IN + p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
    }

    private String text(double inches) {
        return Double.isNaN(inches) ? "not seen" : String.format("%.1f in", inches);
    }

    @Override
    public void stop() { limelight.stop(); }

    // ==================== THE BRAIN: decides if the HIVE tipped ====================

    /**
     * Decides which CELL of a HIVE is up, and counts tips, from the heights of two AprilTags:
     * one on the AUDIENCE-side CELL and one on the FAR-side CELL.
     *
     * Two ways to see a tip:
     *  1. SEEN:     the tags show that the other CELL is now the high one.
     *  2. INFERRED: the tags started to swing and then disappeared. The tags are on the bottom of the
     *               CELLS, so after a tip they can face away from the robot.
     * Tags that disappear WITHOUT swinging first (robot in the way, camera turned) do not count.
     *
     * No robot hardware in here, so it can be tested on a computer. All heights are inches.
     */
    public static class HiveTipDetector {

        public enum Side {
            AUDIENCE, FAR;
            public Side other() { return this == AUDIENCE ? FAR : AUDIENCE; }
        }

        // ---- Tuning ----
        static final double BOTH_TAGS_DIFF = 6.0;    // both seen: one must be this much higher
        static final double ONE_TAG_MARGIN = 4.0;    // one seen: must be this far from the middle height
        static final double SWING_INCHES = 4.0;      // moved this far from rest = the HIVE is swinging
        static final double CONFIRM_SECONDS = 0.30;  // must look the same for this long
        static final double LOST_SECONDS = 0.50;     // swinging, then gone this long = tipped
        static final double UNDO_SECONDS = 3.0;      // an inferred tip can be taken back for this long
        static final double MAX_GAP_SECONDS = 0.50;  // camera data stopped for longer: forget the swing

        private double midHeight;                    // halfway between the high tag and the low tag
        private Side up = null;                      // null = not known yet
        private int tips = 0;
        private boolean lastTipInferred = false;
        private double inferredAt = -100;

        private Side candidate = null;
        private double candidateSince = 0;
        private double restAudience = Double.NaN, restFar = Double.NaN;
        private int swingFrames = 0;
        private double lastSeen = -100, lastTime = Double.NaN;

        public HiveTipDetector(double startingMidHeight) { midHeight = startingMidHeight; }

        /**
         * Call once per NEW camera frame. Use Double.NaN for a tag that is not in the frame.
         * Returns true on the one frame where a tip is detected.
         */
        public boolean update(double time, double audience, double far) {
            double dt = Double.isNaN(lastTime) ? 0 : time - lastTime;
            lastTime = time;
            if (dt > MAX_GAP_SECONDS) {              // no camera data for a while: don't guess
                swingFrames = 0;
                candidate = null;
            }

            boolean seeA = !Double.isNaN(audience), seeF = !Double.isNaN(far);

            // ---- No tags: tipped only if the HIVE was already swinging ----
            if (!seeA && !seeF) {
                candidate = null;
                if (up != null && isSwinging() && time - lastSeen >= LOST_SECONDS) {
                    setUp(up.other());
                    tips++;
                    lastTipInferred = true;
                    inferredAt = time;
                    return true;
                }
                return false;
            }
            lastSeen = time;

            // ---- Which CELL looks high in this frame? ----
            Side now = null;
            if (seeA && seeF) {
                double diff = audience - far;
                if (Math.abs(diff) > BOTH_TAGS_DIFF) now = diff > 0 ? Side.AUDIENCE : Side.FAR;
            } else {
                double offset = (seeA ? audience : far) - midHeight;
                Side seen = seeA ? Side.AUDIENCE : Side.FAR;
                if (Math.abs(offset) > ONE_TAG_MARGIN) now = offset > 0 ? seen : seen.other();
            }

            // ---- Is it moving away from where it was resting? ----
            if (up != null) {
                double swing = 0;
                if (seeA && !Double.isNaN(restAudience)) swing = Math.max(swing, swingOf(Side.AUDIENCE, audience, restAudience));
                if (seeF && !Double.isNaN(restFar)) swing = Math.max(swing, swingOf(Side.FAR, far, restFar));
                if (swing > SWING_INCHES) {
                    swingFrames++;
                } else {
                    swingFrames = 0;
                    if (now == up) {                 // resting: slowly follow the resting heights
                        double k = Math.min(1, dt);
                        if (seeA) restAudience = Double.isNaN(restAudience) ? audience : restAudience + k * (audience - restAudience);
                        if (seeF) restFar = Double.isNaN(restFar) ? far : restFar + k * (far - restFar);
                        if (seeA && seeF) midHeight += k * ((audience + far) / 2 - midHeight);
                    }
                }
            }

            // ---- Accept a new position only after it holds still ----
            if (now != candidate) {
                candidate = now;
                candidateSince = time;
            }
            if (now == null || now == up || time - candidateSince < CONFIRM_SECONDS) return false;

            boolean firstLook = up == null;
            boolean undo = lastTipInferred && time - inferredAt < UNDO_SECONDS;
            setUp(now);
            lastTipInferred = false;
            if (firstLook) return false;             // just learned the starting position
            if (undo) {                              // it swung back, so it never really tipped
                tips--;
                return false;
            }
            tips++;
            return true;
        }

        /** How far a tag has moved toward the tipped position. */
        private double swingOf(Side side, double height, double rest) {
            return side == up ? rest - height : height - rest;
        }

        private void setUp(Side side) {
            up = side;
            candidate = null;
            swingFrames = 0;
            restAudience = Double.NaN;
            restFar = Double.NaN;
        }

        /** Forget everything except the middle height. Pass the CELL that is up, or null to let the camera find it. */
        public void reset(Side startingUp) {
            setUp(startingUp);
            tips = 0;
            lastTipInferred = false;
            lastTime = Double.NaN;
        }

        public Side getUp() { return up; }
        public int getTips() { return tips; }
        public boolean isSwinging() { return swingFrames >= 2; }
        public boolean wasLastTipInferred() { return lastTipInferred; }
        public double getMidHeight() { return midHeight; }
    }
}
