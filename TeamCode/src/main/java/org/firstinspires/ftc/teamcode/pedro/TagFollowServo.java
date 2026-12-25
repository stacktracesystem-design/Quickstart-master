package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Shows the distance to an AprilTag and turns a servo so the Limelight follows it.
 * The Limelight must be mounted ON the part that the servo turns.
 *
 * Gamepad 1:  A = start following   B = stop   X = flip direction   Y = cable is straight (reset limit)
 */
@TeleOp(name = "Tag Follow Servo", group = "Vision")
public class TagFollowServo extends OpMode {

    // ---- Names in the robot configuration ----
    private static final String LIMELIGHT_NAME = "limelight";
    private static final String SERVO_NAME = "servo";
    private static final String LIGHT_NAME = "rgb";   // goBILDA RGB Indicator Light, set up as "Servo"

    // ---- What to follow ----
    private static final int PIPELINE = 8;
    private static final int TARGET_ID = -1;          // -1 = closest tag, or a tag number such as 34

    // ---- Light: green = lined up, red = not lined up or no tag ----
    private static final double LIGHT_RED = 0.28;
    private static final double LIGHT_GREEN = 0.50;
    private static final double LIGHT_OFF = 0.0;
    private static final double GREEN_ON_DEG = 2.0;   // turns green inside this angle
    private static final double GREEN_OFF_DEG = 3.0;  // turns red outside this angle (stops flicker)

    // ---- Tuning ----
    private static final double DEADBAND_DEG = 2.0;   // close enough: don't move
    private static final long MAX_AGE_MS = 150;       // ignore camera data older than this

    // Continuous mode: servo power = KP * angle + KD * how fast the angle changes
    private static final double KP = 0.004; 
    private static final double KD = 0.0002;
    private static final double MIN_POWER = 0.015;    // just enough to get the servo moving
    private static final double MAX_POWER = 0.12;

    // Continuous mode cable limit. This is an ESTIMATE from power and time, because the servo
    // does not report its angle. It drifts, so still watch the cable.
    private static final double FULL_SPEED_DEG_PER_SEC = 1400.0;
    private static final double MAX_TURN_DEG = 150.0;

    // Standard (position) mode: move part of the way to the tag on each camera frame
    private static final double SERVO_RANGE_DEG = 300.0;
    private static final double STEP_FRACTION = 0.15;
    private static final double MIN_POSITION = 0.10;
    private static final double MAX_POSITION = 0.90;

    private Limelight3A limelight;
    private CRServo crServo;       // used if configured as "Continuous Rotation Servo"
    private Servo posServo;        // used if configured as "Servo"

    private Servo light;           // null if there is no light in the configuration
    private boolean linedUp = false;

    private boolean following = false;
    private int direction = 1;
    private boolean lastX = false;

    private int lockedId = -1;
    private double lastTx = 0;
    private double lastFrameTime = -1;
    private double lastFrameSeconds = 0;
    private double power = 0;
    private double position = 0.5;
    private double smoothInches = -1;
    private double turnEstimateDeg = 0;
    private double lastLoopSeconds = 0;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);

        crServo = hardwareMap.tryGet(CRServo.class, SERVO_NAME);
        if (crServo == null) {
            posServo = hardwareMap.get(Servo.class, SERVO_NAME);
        }

        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        if (light != null) {
            light.setPosition(LIGHT_RED);
        }

        telemetry.addData("Light", light != null ? "found" : "NOT FOUND (name it " + LIGHT_NAME + ")");
        telemetry.addData("Servo mode", crServo != null ? "continuous" : "standard");
        telemetry.addLine("A = follow   B = stop   X = flip direction   Y = cable straight");
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
        lastLoopSeconds = getRuntime();
    }

    @Override
    public void loop() {
        if (gamepad1.a && !following) {
            following = true;
            lastFrameTime = -1;
            if (posServo != null) {
                posServo.setPosition(position);
            }
        }
        if (gamepad1.b) {
            following = false;
        }
        if (gamepad1.x && !lastX) {
            direction = -direction;
        }
        lastX = gamepad1.x;
        if (gamepad1.y) {
            turnEstimateDeg = 0;
        }

        LLResult result = limelight.getLatestResult();
        LLResultTypes.FiducialResult tag = null;
        if (result != null && result.isValid() && result.getStaleness() < MAX_AGE_MS) {
            tag = chooseTag(result);
        }

        if (tag == null) {
            // No tag: stop, so the servo never spins blindly.
            power = 0;
            lockedId = -1;
            lastFrameTime = -1;
            smoothInches = -1;
            linedUp = false;
            telemetry.addLine("No tag");
        } else {
            double tx = tag.getTargetXDegrees();
            if (result.getTimestamp() != lastFrameTime) {
                onNewFrame(tag, tx, result.getTimestamp());
            }
            linedUp = Math.abs(tx) < (linedUp ? GREEN_OFF_DEG : GREEN_ON_DEG);
            telemetry.addData("Tag", tag.getFiducialId());
            telemetry.addData("Distance", "%.1f in  (%.0f cm)", smoothInches, smoothInches * 2.54);
            telemetry.addData("Angle off center", "%.1f deg", tx);
        }

        if (light != null) {
            light.setPosition(linedUp ? LIGHT_GREEN : LIGHT_RED);
        }
        telemetry.addData("Lined up", linedUp ? "YES (green)" : "no (red)");

        if (!following) {
            power = 0;
        }
        double loopSeconds = getRuntime() - lastLoopSeconds;
        lastLoopSeconds += loopSeconds;
        if (crServo != null) {
            // Add up what the servo did since the last loop, then block turning past the limit.
            turnEstimateDeg += crServo.getPower() * FULL_SPEED_DEG_PER_SEC * loopSeconds;
            boolean atLimit = Math.abs(turnEstimateDeg) >= MAX_TURN_DEG
                    && power * turnEstimateDeg > 0;
            double safePower = atLimit ? 0 : power;
            crServo.setPower(safePower);
            telemetry.addData("Servo power", "%.3f", safePower);
            telemetry.addData("Turned (estimate)", "%.0f deg", turnEstimateDeg);
            if (atLimit) {
                telemetry.addLine("CABLE LIMIT: straighten the cable, then press Y");
            }
        } else {
            telemetry.addData("Servo position", "%.3f", position);
        }
        telemetry.addData("Following", following ? "ON" : "off (press A)");
        telemetry.addData("Direction", direction);
        telemetry.update();
    }

    /** Runs once for each new camera frame. */
    private void onNewFrame(LLResultTypes.FiducialResult tag, double tx, double frameTime) {
        boolean sameTag = tag.getFiducialId() == lockedId && lastFrameTime >= 0;
        double now = getRuntime();
        double dt = now - lastFrameSeconds;

        double inches = distanceInches(tag);
        smoothInches = (sameTag && smoothInches > 0) ? 0.7 * smoothInches + 0.3 * inches : inches;

        if (Math.abs(tx) < DEADBAND_DEG) {
            power = 0;
        } else if (crServo != null) {
            double rate = (sameTag && dt > 0.005) ? (tx - lastTx) / dt : 0;
            double p = KP * tx + KD * rate + Math.signum(tx) * MIN_POWER;
            power = direction * Range.clip(p, -MAX_POWER, MAX_POWER);
        } else if (following) {
            position += direction * STEP_FRACTION * tx / SERVO_RANGE_DEG;
            position = Range.clip(position, MIN_POSITION, MAX_POSITION);
            posServo.setPosition(position);
        }

        lockedId = tag.getFiducialId();
        lastTx = tx;
        lastFrameTime = frameTime;
        lastFrameSeconds = now;
    }

    /** Keeps the tag it is already following; otherwise picks TARGET_ID or the closest tag. */
    private LLResultTypes.FiducialResult chooseTag(LLResult result) {
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult t : result.getFiducialResults()) {
            int id = t.getFiducialId();
            if (TARGET_ID >= 0 && id != TARGET_ID) {
                continue;
            }
            if (id == lockedId) {
                return t;
            }
            if (best == null || distanceInches(t) < distanceInches(best)) {
                best = t;
            }
        }
        return best;
    }

    /** Straight-line distance from the camera lens to the center of the tag. */
    private double distanceInches(LLResultTypes.FiducialResult tag) {
        Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
        return Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    }

    @Override
    public void stop() {
        if (crServo != null) {
            crServo.setPower(0);
        }
        if (light != null) {
            light.setPosition(LIGHT_OFF);
        }
        limelight.stop();
    }
}
