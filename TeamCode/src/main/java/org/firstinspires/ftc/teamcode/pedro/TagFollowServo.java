package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber;

import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.URL;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

/**
 * Shows the distance to an AprilTag and turns a servo so the Limelight follows it.
 * The Limelight must be mounted ON the part that the servo turns.
 *
 * Follows by itself as soon as you press Start.
 *
 * If it can't see the tag, it sweeps left and right until it does. It never turns a full circle.
 * Remembers where the tag was. If the tag is hidden, it turns back to that direction, and it uses the
 * Control Hub's gyro to keep pointing there when the robot turns. In continuous mode the servo's angle
 * is an ESTIMATE that drifts; every time the camera sees the tag again, the memory is corrected.
 *
 * AIMING BY ODOMETRY: the turret knows where the robot is on the field (Pedro coordinates, same as the autos)
 * and where the target is, so it aims without seeing the tag. The camera corrects it whenever it sees the tag.
 *   In INIT (gamepad 1):  B = robot is on the RED auto start spot   X = robot is on the BLUE auto start spot
 *                         D-pad left/right = turret's straight ahead faces the robot's BACK / FRONT (saved)
 *                         If an auto just ran, its last position is used by itself.
 *   While running:        LEFT TRIGGER = save the target's spot on the field (once, while it sees the tag)
 *
 * Gamepad 1:  B = stop   A = follow again (and look for the tag again)   X = flip direction (normally automatic)   Y = cable is straight (reset limit)
 *             D-pad up/down = choose which tag to follow
 *             Bumpers = turn the servo by hand (test)   D-pad left/right = KP down/up
 *             Push right stick = point at that angle (up = straight ahead, right = 90 deg right)
 *             BACK = learn real angles (tag must be still, in view, 3 feet or more away)
 *             Click right / left stick = KD up / down   START = step size (tuning is saved when you press Stop)
 *
 * Gamepad 2 (shooter): hold RIGHT TRIGGER = spin the shooter   hold Y = feed   hold X = back out
 *             D-pad up/down = speed +/- 25   D-pad right/left = speed +/- 100   (switches to MANUAL speed)
 *             A = save this distance, speed and aim as a good shot   B = delete the saved shot nearest this distance
 *             RIGHT BUMPER (hold) = spin up, then feed by itself ONLY when aimed and up to speed
 *             Press left / right stick = aim a little left / right of the tag (saved with the shot)
 *             BACK = shoot-while-moving on / off (needs the Pinpoint; tune SHOT_FLIGHT_SEC first)
 *             LEFT BUMPER = switch between AUTO speed (from the saved shots) and MANUAL
 */
@TeleOp(name = "Tag Follow Servo", group = "Vision")
public class TagFollowServo extends OpMode {

    // ---- Names in the robot configuration ----
    private static final String LIMELIGHT_NAME = "limelight";
    private static final String SERVO_NAME = "servo";
    private static final String IMU_NAME = "imu";     // built into the Control Hub
    private static final String LIGHT_NAME = "rgb";   // goBILDA RGB Indicator Light, set up as "Servo"

    // ---- What to follow ----
    private static final int PIPELINE = 8;
    private static final int START_TAG_ID = 34;       // the ONE tag to follow; D-pad changes it
    private static final int MIN_TAG_ID = 30;         // BIOBUZZ tags are 30 to 45
    private static final int MAX_TAG_ID = 45;

    // Tags come in groups of four on one CELL: 30-33, 34-37, 38-41, 42-45. If the target is blocked,
    // the turret uses the others in its group, corrected for how far they are from the target.

    // ---- Odometry: remembers the tag's real spot while the robot drives (same settings as Constants) ----
    private static final String PINPOINT_NAME = "pinpoint";
    private static final double POD_X_OFFSET = -1.5039208179383765;
    private static final double POD_Y_OFFSET = -0.20241286810927503;
    private static final double TURRET_FORWARD_INCHES = 0;  // turret center: how far in front of the robot's center
    private static final double TURRET_LEFT_INCHES = 0;     // turret center: how far left of the robot's center
    private static final double[] RED_START = {36, 8, 90};          // same as TeleOpOnMain: x, y, degrees
    private static final double[] BLUE_START = {105.5, 133.5, 270};
    private static final double ODOMETRY_SHOT_SEC = 3.0;    // may auto-feed this long after last seeing the tag
    private static final String FIELD_FILE = "TagFollowField.txt";  // kept on the Control Hub
    private static final double CAMERA_TILT_DEG = 0;      // how far the camera is tipped UP from level
    private static final double SHOT_FLIGHT_SEC = 0.5;    // NOT MEASURED YET: how long a shot is in the air
    private static final double MAX_LEAD_DEG = 15.0;

    // ---- Light: green = the Limelight sees the tag, red = it does not ----
    private static final double LIGHT_RED = 0.28;
    private static final double LIGHT_GREEN = 0.50;
    private static final double LIGHT_BLUE = 0.611;
    private static final double LIGHT_WHITE = 1.0;
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_HOLD_SEC = 0.2;  // stay green through very short dropouts

    // ---- How the Control Hub is mounted (for the gyro). Change if it is not flat, logo up. ----
    private static final RevHubOrientationOnRobot HUB_MOUNT = new RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.UP,
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

    // ---- Tuning ----
    private static final double ANGLE_TOLERANCE = 0.5;   // within this many degrees = on target, servo off
    private static final long MAX_AGE_MS = 150;       // ignore camera data older than this

    // PD controller, as in Brogan M. Pratt's turret tutorial:
    //   power = KP * error + KD * (error - last error) / time,   never more than MAX_POWER.
    // P: farther off = faster. D: slows it down as it gets close. No I term.
    // Tune it while running: raise KP until it swings past the tag, bring it back a little, then add a tiny KD.
    private static final double START_KP = 0.020;
    private static final double START_KD = 0.0003;
    private static final double[] STEP_SIZES = {0.01, 0.001, 0.0001};
    private static final String TUNE_FILE = "TagFollowTune.txt";    // kept on the Control Hub
    private static final double EXTRA_DELAY_SEC = 0.03;  // servo reaction time, added to the camera delay
    private static final double MIN_POWER = 0.04;       // small push, only used while searching
    private static final double MANUAL_POWER = 0.30;    // bumper test
    private static final double MAX_POWER = 0.4;         // most power the PD controller may use

    // Continuous mode: the first time it sees the tag, it turns a little and watches which way the
    // picture moves. That tells it the right direction, and that the servo really turns the camera.
    private static final double CAL_START_POWER = 0.04;
    private static final double CAL_RAMP_PER_SEC = 0.15;
    private static final double CAL_MOVE_DEG = 4.0;
    private static final double CAL_TIMEOUT_SEC = 1.5;

    // Memory: when the tag is hidden, turn back to where it was, look a little to each side, then wait there.
    private static final double LOST_WAIT_SEC = 0.25;     // ignore very short dropouts
    private static final double MEMORY_KP = 0.004;
    private static final double MEMORY_MAX_POWER = 0.15;
    private static final double MEMORY_DEADBAND_DEG = 4.0;
    private static final double LOOK_DEG = 30.0;          // how far to look to each side
    private static final double LOOK_PERIOD_SEC = 3.0;    // time for one look left and right
    private static final int LOOKS = 1;

    // Scan: if it still can't see the tag, sweep left and right (never a full circle) until it does.
    // In continuous mode the angle estimate drifts, so it rests after SCAN_PASSES to protect the cable.
    private static final double SCAN_LIMIT_DEG = 110.0;   // each side of straight ahead
    private static final double SCAN_POWER = 0.07;
    private static final int SCAN_PASSES = 6;
    private static final double SCAN_PAUSE_SEC = 0.35;    // stop at each end so the camera can catch up
    private static final double CAL_SETTLE_SEC = 0.35;    // let the servo stop before the direction check

    // Continuous mode cable limit. This is an ESTIMATE from power and time, because the servo
    // does not report its angle. It drifts, so still watch the cable.
    private static final double FULL_SPEED_DEG_PER_SEC = 1400.0;
    private static final double MAX_TURN_DEG = 150.0;

    // Learn mode: makes small turns while watching a still tag, to measure the servo's real speed.
    private static final double[] LEARN_POWERS = {0.05, 0.08, 0.12};
    private static final int LEARN_REPEATS = 2;
    private static final double LEARN_TURN_DEG = 16.0;
    private static final double LEARN_SETTLE_SEC = 0.45;
    private static final double LEARN_MEASURE_SEC = 0.25;
    private static final String LEARN_FILE = "TagFollowServo.txt";   // kept on the Control Hub

    // Standard (position) mode: move part of the way to the tag on each loop
    private static final double SERVO_RANGE_DEG = 270.0;   // what FTC positions 0 to 1 cover on this servo
    private static final double STEP_FRACTION = 0.15;
    private static final double MIN_POSITION = 0.10;
    private static final double MAX_POSITION = 0.90;

    // ---- Shooter: same motor, numbers and speed control as TeleOpOnMain ----
    private static final String SHOOTER_NAME = "shooter";
    private static final String WINDMILL_NAME = "servo_3";
    private static final double SHOOTER_ENCODER_SIGN = -1.0;
    private static final double SHOOTER_P = 76.545;
    private static final double SHOOTER_F = 12.6;
    private static final double SHOOTER_START_TPS = 1450;
    private static final double SHOOTER_MAX_TPS = 2300;
    private static final double SHOOTER_READY_TPS = 50;      // this close to the target speed = ready
    private static final double WINDMILL_FEED = 0.0;
    private static final double WINDMILL_REST = 0.5;
    private static final double WINDMILL_REVERSE = 1.0;
    private static final double SAME_SPOT_INCHES = 3.0;      // saving this close to an old shot replaces it
    private static final String SHOTS_FILE = "TagFollowShots.txt";   // kept on the Control Hub

    private DcMotorEx shooter;          // null if not in the configuration
    private Servo windmill;             // null if not in the configuration
    private final TreeMap<Double, Double> shots = new TreeMap<>();   // distance in inches -> speed
    private double manualTps = SHOOTER_START_TPS;
    private final TreeMap<Double, Double> aims = new TreeMap<>();    // distance in inches -> degrees right of the tag
    private double manualAim = 0;
    private double aimOffset = 0;           // in use now
    private double aimAngle = 0;            // where the shooter should point
    private double rangeInches = -1;        // distance used to pick the speed
    private boolean leadOn = false;
    private double readySince = -1;
    private boolean last2AimLeft, last2AimRight, last2Back;

    private GoBildaPinpointDriver pinpoint;  // null if not in the configuration
    private double xNow = 0, yNow = 0, vxNow = 0, vyNow = 0;
    private boolean tagSpotKnown = false;
    private double turretFaces = 0;          // 0 = straight ahead is the robot's front, 180 = its back
    private boolean fieldKnown = false;      // true once we know where the robot is on the field
    private String fieldSource = "NOT SET: press B (red) or X (blue) in INIT";
    private boolean aimByField = false;      // true when the target's field spot was loaded
    private final Map<Integer, double[]> fieldSpots = new TreeMap<>();   // tag -> {x, y, rise}
    private String fieldNote = "";
    private boolean zeroGood = false;        // straight ahead is trusted: angles were learned before this run, or Y was pressed
    private boolean lastSaveSpot = false;
    private double tagX = 0, tagY = 0;       // the tag's spot on the floor plan, in inches
    private double tagRise = 0;              // how much farther the straight line is than the floor distance
    private double smoothFloor = -1;
    private final Map<Integer, double[]> groupOffset = new TreeMap<>();  // tag -> {inches sideways, extra inches}

    private boolean autoSpeed = false;
    private double lastGoodInches = -1;
    private String shotMessage = "";
    private boolean last2Up, last2Down, last2Left, last2Right, last2A, last2B, last2Bumper;

    private volatile Limelight3A limelight;

    // Connection check. It runs beside the main program and only works while the camera is not connected.
    private volatile boolean checking = false;
    private volatile Limelight3A betterLimelight;   // the camera at an address that really answers
    private volatile String usbNetwork = "checking...";
    private volatile String cameraCheck = "checking...";
    private CRServo crServo;       // used if configured as "Continuous Rotation Servo"
    private Servo posServo;        // used if configured as "Servo"

    private Servo light;           // the light, if configured as "Servo" (correct)
    private CRServo lightCr;       // the light, if configured as "Continuous Rotation Servo" (also works)

    private boolean following = false;
    private int direction = 1;
    private boolean lastA = false;
    private boolean lastX = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private int targetId = START_TAG_ID;
    private double kp = START_KP;
    private double kd = START_KD;
    private int stepIndex = 1;
    private boolean tuned = false;
    private boolean lastStart = false;
    private double pdLastError = 0;
    private double pdLastSeconds = -1;
    private boolean lastFaster = false;
    private boolean lastSlower = false;
    private boolean lastLeft = false;
    private boolean lastRight = false;

    private int lockedId = -1;
    private double lastTx = 0;
    private double lastFrameTime = -1;
    private double power = 0;
    private double position = 0.5;
    private double smoothInches = -1;
    private double turnEstimateDeg = 0;

    // Servo speed = gain * (power - dead). Index 0 = positive power, 1 = negative power.
    private final double[] gain = {FULL_SPEED_DEG_PER_SEC, FULL_SPEED_DEG_PER_SEC};
    private final double[] dead = {0, 0};
    private String learnMessage = "not learned yet: press BACK";
    private boolean learning = false;
    private boolean lastBack = false;
    private int learnPhase = 0;                  // 0 = settle, 1 = measure, 2 = turning
    private double learnPhaseStart = 0;
    private double learnSum = 0;
    private int learnSamples = 0;
    private double learnTxBefore = 0;
    private boolean learnTurned = false;
    private int learnSide = 1;                   // servo direction of this turn
    private double learnPower = 0;
    private double learnOnSeconds = 0;
    private double learnTurnBefore = 0;
    private final int[] learnCount = new int[2];
    private final double[][] learnSpeed = new double[2][LEARN_POWERS.length * LEARN_REPEATS];
    private double lastLoopSeconds = 0;
    private double lastSeenSeconds = 0;
    private IMU imu;                      // null if not in the configuration
    private double lastTagSeconds = -10;  // last time the camera really saw the tag
    private boolean haveMemory = false;
    private double memoryAngle = 0;       // where the tag was: degrees right of straight ahead
    private double memoryYaw = 0;         // which way the robot faced at that moment
    private double arrivedSeconds = -1;   // when it finished turning back to the remembered direction
    private double arrivedYaw = 0;
    private int scanSide = 1;
    private int scanPasses = 0;
    private double scanPauseUntil = -1;
    private boolean scanning = false;
    private double calSeenSeconds = -1;
    private int calSide = 1;              // which way the direction check pushes

    // Recent servo turn and robot heading, to know where the camera pointed when a picture was taken.
    private static final int HISTORY = 200;
    private final double[] pastTime = new double[HISTORY];
    private final double[] pastTurn = new double[HISTORY];
    private final double[] pastYaw = new double[HISTORY];
    private final double[] pastX = new double[HISTORY];
    private final double[] pastY = new double[HISTORY];
    private int historyCount = 0;
    private double yawNow = 0;
    private boolean calibrated = false;
    private boolean calFailed = false;
    private double calStartSeconds = -1;
    private double calStartTx = 0;
    private int wrongWay = 0;             // counts pictures where the tag moved the wrong way
    private double lastPictureAngle = 0;

    @Override
    public void init() {
        // If the Limelight is missing, keep going so the servo and light can still be tested.
        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight == null) {
            for (Limelight3A any : hardwareMap.getAll(Limelight3A.class)) {
                limelight = any;          // found one with a different name: use it
                break;
            }
        }
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.start();            // start now so Init already shows whether it is connected
        }
        checking = true;
        Thread checker = new Thread(this::checkConnection, "LimelightCheck");
        checker.setDaemon(true);
        checker.start();

        crServo = hardwareMap.tryGet(CRServo.class, SERVO_NAME);
        if (crServo == null) {
            posServo = hardwareMap.tryGet(Servo.class, SERVO_NAME);
        }

        imu = hardwareMap.tryGet(IMU.class, IMU_NAME);
        if (imu != null) {
            imu.initialize(new IMU.Parameters(HUB_MOUNT));
        }

        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        if (light == null) {
            lightCr = hardwareMap.tryGet(CRServo.class, LIGHT_NAME);
        }
        loadLearned();
        zeroGood = crServo == null || gain[0] != FULL_SPEED_DEG_PER_SEC || gain[1] != FULL_SPEED_DEG_PER_SEC;

        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (pinpoint != null) {
            // Same settings as Constants. The position is not reset, only used to see how far the robot moved.
            pinpoint.setOffsets(POD_X_OFFSET, POD_Y_OFFSET, DistanceUnit.INCH);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.REVERSED);
        }
        loadField();
        loadTuning();
        if (pinpoint != null && PoseStorage.lastPose != null) {
            Pose last = PoseStorage.lastPose;
            setFieldPosition(last.x(), last.y(), Math.toDegrees(last.heading()), "from the last auto");
        }

        shooter = hardwareMap.tryGet(DcMotorEx.class, SHOOTER_NAME);
        if (shooter != null) {
            shooter.setDirection(DcMotorSimple.Direction.REVERSE);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        windmill = hardwareMap.tryGet(Servo.class, WINDMILL_NAME);
        loadShots();
        autoSpeed = shots.size() >= 2;
        setLight(LIGHT_RED);
        showHardware();
        telemetry.update();
    }

    /** After Init and before Start: the light changes color every second, to prove it works. */
    @Override
    public void init_loop() {
        double[] colors = {LIGHT_RED, LIGHT_GREEN, LIGHT_BLUE, LIGHT_WHITE};
        String[] names = {"RED", "GREEN", "BLUE", "WHITE"};
        int i = (int) getRuntime() % colors.length;
        setLight(colors[i]);
        if (gamepad1.b) {
            setFieldPosition(RED_START[0], RED_START[1], RED_START[2], "RED start spot");
            targetId = 34;
        } else if (gamepad1.x) {
            setFieldPosition(BLUE_START[0], BLUE_START[1], BLUE_START[2], "BLUE start spot");
            targetId = 38;
        }
        if (gamepad1.dpad_left || gamepad1.dpad_right) {
            double faces = gamepad1.dpad_left ? 180 : 0;
            if (faces != turretFaces) {
                turretFaces = faces;
                saveField();
            }
        }
        readRobotPosition();
        showField();
        telemetry.addData("LIGHT TEST, should be", names[i]);
        showHardware();
        telemetry.addLine("Starts by itself   B = stop   A = follow again   X = flip direction   Y = cable straight");
        telemetry.update();
    }

    private void setLight(double color) {
        if (light != null) {
            light.setPosition(color);
        } else if (lightCr != null) {
            lightCr.setPower(2 * color - 1);   // same signal as setPosition(color)
        }
    }

    /** Switches to the camera address that answers, if the check found one. */
    private void useBetterLimelight() {
        Limelight3A better = betterLimelight;
        if (better != null) {
            betterLimelight = null;
            if (limelight != null) {
                limelight.stop();
            }
            limelight = better;
            limelight.setPollRateHz(100);
            limelight.start();
        }
    }

    /** Runs in the background: picks the pipeline once connected, and finds out why when it is not. */
    private void checkConnection() {
        boolean pipelineSet = false;
        while (checking) {
            try {
                Limelight3A camera = limelight;
                if (camera != null && camera.isConnected()) {
                    if (!pipelineSet) {
                        pipelineSet = camera.pipelineSwitch(PIPELINE);
                    }
                } else {
                    pipelineSet = false;
                    findCamera();
                }
                Thread.sleep(1000);
            } catch (InterruptedException e) {
                return;
            } catch (Exception e) {
                cameraCheck = "check failed: " + e;
            }
        }
    }

    private void findCamera() throws Exception {
        Set<String> addresses = new LinkedHashSet<>();
        StringBuilder networks = new StringBuilder();
        for (NetworkInterface n : Collections.list(NetworkInterface.getNetworkInterfaces())) {
            if (n.isLoopback() || n.getName().startsWith("wlan") || n.getName().startsWith("p2p")) {
                continue;
            }
            for (InetAddress a : Collections.list(n.getInetAddresses())) {
                if (a instanceof Inet4Address) {
                    String ip = a.getHostAddress();
                    networks.append(n.getName()).append(" ").append(ip).append("  ");
                    addresses.add(ip.substring(0, ip.lastIndexOf('.')) + ".1");
                }
            }
        }
        usbNetwork = networks.length() > 0 ? networks.toString() : "NONE (cable, port or camera)";
        addresses.add("172.29.0.1");
        addresses.add("172.28.0.1");

        StringBuilder results = new StringBuilder();
        for (String ip : addresses) {
            long start = System.currentTimeMillis();
            HttpURLConnection c = null;
            try {
                c = (HttpURLConnection) new URL("http://" + ip + ":5807/results").openConnection();
                c.setConnectTimeout(1500);
                c.setReadTimeout(3000);
                int code = c.getResponseCode();
                long ms = System.currentTimeMillis() - start;
                results.append(ip).append(": YES, ").append(ms).append(" ms, code ").append(code).append("  ");
                Limelight3A camera = limelight;
                boolean alreadyUsed = camera != null && camera.getConnectionInfo().contains(ip);
                if (code == 200 && !alreadyUsed && betterLimelight == null) {
                    betterLimelight = new Limelight3A(EthernetOverUsbSerialNumber.fromIpAddress(ip, "eth0"),
                            LIMELIGHT_NAME, InetAddress.getByName(ip));
                }
                if (code == 200) {
                    break;
                }
            } catch (Exception e) {
                results.append(ip).append(": no (").append(e.getClass().getSimpleName()).append(")  ");
            } finally {
                if (c != null) {
                    c.disconnect();
                }
            }
        }
        cameraCheck = results.toString();
    }

    /** Shows which ports the configuration uses, so they can be compared with the real plugs. */
    private void showHardware() {
        useBetterLimelight();
        if (limelight != null && limelight.isConnected()) {
            telemetry.addData("limelight", "connected");
        } else {
            telemetry.addData("limelight", limelight == null
                    ? "NOT IN CONFIGURATION" : "NOT CONNECTED, saved as " + limelight.getConnectionInfo());
            telemetry.addData("1. Hub's USB network", usbNetwork);
            telemetry.addData("2. Camera answers", cameraCheck);
        }
        telemetry.addData("servo", crServo != null ? "continuous, port " + crServo.getPortNumber()
                : posServo != null ? "standard, port " + posServo.getPortNumber()
                : "NOT FOUND: add " + SERVO_NAME);
        telemetry.addData("rgb light", light != null ? "port " + light.getPortNumber()
                : lightCr != null ? "port " + lightCr.getPortNumber()
                : "NOT FOUND: add a Servo named " + LIGHT_NAME);
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            telemetry.addData("Battery", "%.1f V", v.getVoltage());
        }
    }

    @Override
    public void start() {
        lastLoopSeconds = getRuntime();
        lastSeenSeconds = getRuntime();
        following = true;                 // follow right away; B stops, A resumes
        lastX = gamepad1.x;               // B and X were used in INIT: don't count them again
        useFieldSpot();
        if (posServo != null) {
            posServo.setPosition(position);
        }
    }

    @Override
    public void loop() {
        // First, add up how far the servo turned since the last loop, so everything below uses the newest angle.
        double loopSeconds = getRuntime() - lastLoopSeconds;
        lastLoopSeconds += loopSeconds;
        if (crServo != null) {
            turnEstimateDeg += servoSpeed(crServo.getPower()) * loopSeconds;
        }

        if (gamepad1.a && (!following || !lastA)) {
            following = true;
            lastFrameTime = -1;
            lastSeenSeconds = getRuntime();
            arrivedSeconds = -1;          // look for the tag again
            scanPasses = 0;
            aimByField = false;           // stop trusting the saved spot and search
            calFailed = false;            // A also tries the direction check again
            calStartSeconds = -1;
            if (posServo != null) {
                posServo.setPosition(position);
            }
        }
        lastA = gamepad1.a;
        if (gamepad1.b) {
            following = false;
            if (learning) {
                learning = false;
                learnMessage = "stopped early, nothing saved";
            }
        }
        if (gamepad1.x && !lastX) {
            direction = -direction;
            calibrated = true;            // the driver chose the direction
            calFailed = false;
            forgetTag();
            saveLearned();
            useFieldSpot();
        }
        lastX = gamepad1.x;
        if (gamepad1.dpad_up && !lastUp) {
            targetId = Math.min(targetId + 1, MAX_TAG_ID);
            forgetTag();
            useFieldSpot();
        }
        if (gamepad1.dpad_down && !lastDown) {
            targetId = Math.max(targetId - 1, MIN_TAG_ID);
            forgetTag();
            useFieldSpot();
        }
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        if (gamepad1.dpad_right && !lastRight) {
            kp += STEP_SIZES[stepIndex];
            tuned = true;
        }
        if (gamepad1.dpad_left && !lastLeft) {
            kp = Math.max(kp - STEP_SIZES[stepIndex], 0);
            tuned = true;
        }
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        if (gamepad1.right_stick_button && !lastFaster) {
            kd += STEP_SIZES[stepIndex];
            tuned = true;
        }
        if (gamepad1.left_stick_button && !lastSlower) {
            kd = Math.max(kd - STEP_SIZES[stepIndex], 0);
            tuned = true;
        }
        lastFaster = gamepad1.right_stick_button;
        lastSlower = gamepad1.left_stick_button;
        if (gamepad1.start && !lastStart) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }
        lastStart = gamepad1.start;
        if (gamepad1.back && !lastBack && !learning) {
            if (crServo == null) {
                learnMessage = "not needed: standard mode already knows its angle";
            } else if (!calibrated || !following) {
                learnMessage = "let it lock onto the tag first, then press BACK";
            } else {
                learning = true;
                zeroGood = false;
                learnTurned = false;
                learnCount[0] = learnCount[1] = 0;
                startLearnPhase(0);
            }
        }
        lastBack = gamepad1.back;
        if (gamepad1.y) {
            memoryAngle -= direction * turnEstimateDeg;   // same place, new zero
            turnEstimateDeg = 0;
            historyCount = 0;
            tagSpotKnown = false;
            zeroGood = !learning;
            useFieldSpot();
        }

        readRobotPosition();
        int h = historyCount++ % HISTORY;
        pastTime[h] = getRuntime();
        pastTurn[h] = servoDegrees();
        pastYaw[h] = yawNow;
        pastX[h] = xNow;
        pastY[h] = yNow;

        LLResult result = limelight != null ? limelight.getLatestResult() : null;
        SeenTag tag = null;
        if (result != null && result.isValid() && result.getStaleness() < MAX_AGE_MS) {
            tag = chooseTag(result);
        }

        if (tag == null) {
            // No tag: stop, so the servo never spins blindly.
            power = 0;
            lockedId = -1;
            lastFrameTime = -1;
            smoothInches = -1;
            smoothFloor = -1;
            telemetry.addLine("Tag " + targetId + " not seen");
        } else {
            double tx = tag.tx;
            if (result.getTimestamp() != lastFrameTime) {
                onNewFrame(tag, tx, result);
            }
            lastTagSeconds = getRuntime();
            telemetry.addData("Distance", "%.1f in  (%.0f cm)", smoothInches, smoothInches * 2.54);
            if (tag.standIn != 0) {
                telemetry.addData("Using", "tag " + tag.standIn + " (tag " + targetId + " is blocked)");
            }
            telemetry.addData("Angle off center", "%.1f deg", tx);
        }

        boolean seesTag = getRuntime() - lastTagSeconds < LIGHT_HOLD_SEC;
        setLight(seesTag ? LIGHT_GREEN : LIGHT_RED);
        telemetry.addData("Following only tag", targetId + "  (D-pad up/down to change)");
        telemetry.addData("Sees tag", seesTag ? "YES (green)" : "no (red)");

        // Tag hidden: turn back to where it was, but only while the camera is really sending data.
        updateAim(tag != null);
        boolean saveSpot = gamepad1.left_trigger > 0.7;
        if (saveSpot && !lastSaveSpot) {
            if (!fieldKnown || pinpoint == null) {
                fieldNote = "NOT saved: set the robot's position in INIT first";
            } else if (tag == null || !tagSpotKnown) {
                fieldNote = "NOT saved: the camera must see the tag";
            } else if (!zeroGood) {
                fieldNote = "NOT saved: learn angles (BACK), then Stop, point the turret straight, and Init again";
            } else {
                fieldSpots.put(targetId, new double[]{tagX, tagY, tagRise});
                aimByField = true;
                fieldNote = String.format("Saved tag %d at x %.1f, y %.1f", targetId, tagX, tagY);
                saveField();
            }
        }
        lastSaveSpot = saveSpot;
        boolean usingMemory = false;
        scanning = false;
        boolean cameraOk = result != null && result.getStaleness() < MAX_AGE_MS;
        if (tag != null) {
            lastSeenSeconds = getRuntime();
            arrivedSeconds = -1;
            scanPasses = 0;
            if (haveMemory && following) {
                followPd(aimAngle);
            }
        } else if (cameraOk && haveMemory && following) {
            usingMemory = getRuntime() - lastSeenSeconds > LOST_WAIT_SEC;
            goToMemory();
        } else if (cameraOk && following && !calFailed && calStartSeconds < 0
                && getRuntime() - lastSeenSeconds > LOST_WAIT_SEC) {
            scan();                       // has not seen the tag yet
        }

        if (crServo != null && !calibrated && !scanning) {
            power = calibrate(tag);
            usingMemory = false;
        }

        // Right stick: point the camera at the angle the stick points to, in steps of 15 degrees.
        boolean stick = Math.hypot(gamepad1.right_stick_x, gamepad1.right_stick_y) > 0.7
                && following && !learning && (calibrated || crServo == null);
        double stickAngle = 0;
        if (stick) {
            stickAngle = Math.toDegrees(Math.atan2(gamepad1.right_stick_x, -gamepad1.right_stick_y));
            stickAngle = Range.clip(15.0 * Math.round(stickAngle / 15.0), -SCAN_LIMIT_DEG, SCAN_LIMIT_DEG);
            power = 0;
            scanning = false;
            followPd(stickAngle);
        }

        if (learning) {
            scanning = false;
            usingMemory = false;
            power = learn(tag);
        }

        if (!following) {
            power = 0;
            usingMemory = false;
            calStartSeconds = -1;
        }

        // Bumpers turn the servo directly, without the camera, to prove the servo works.
        int manual = (gamepad1.right_bumper ? 1 : 0) - (gamepad1.left_bumper ? 1 : 0);
        if (manual != 0) {
            power = manual * MANUAL_POWER;
            if (posServo != null) {
                position = Range.clip(position + manual * 0.003, MIN_POSITION, MAX_POSITION);
                posServo.setPosition(position);
            }
        }

        if (smoothInches > 0) {
            lastGoodInches = smoothInches;
        }
        boolean fresh = tag != null || (aimByField && getRuntime() - lastTagSeconds < ODOMETRY_SHOT_SEC);
        updateShooter(fresh && haveMemory && following && !learning && !stick
                && Math.abs(aimAngle - cameraAngle()) < 2.0);

        String status;
        if (manual != 0) {
            status = "MANUAL TEST";
        } else if (learning) {
            status = String.format("LEARNING, turn %d of %d. Keep the tag still",
                    learnCount[0] + learnCount[1] + 1, 2 * LEARN_POWERS.length * LEARN_REPEATS);
        } else if (stick) {
            status = String.format("GOING TO %.0f deg", stickAngle);
        } else if (result == null || result.getStaleness() >= MAX_AGE_MS) {
            status = "NOT MOVING: no data from the Limelight";
        } else if (calFailed) {
            status = "PROBLEM: servo ran but the camera did not turn. Press A to retry";
        } else if (following && crServo != null && !calibrated && tag != null) {
            status = "Checking direction, keep the tag still";
        } else if (scanning) {
            status = "SCANNING for tag " + targetId;
        } else if (following && haveMemory && Math.abs(aimAngle) > MAX_TURN_DEG) {
            status = "TURN THE ROBOT: the target is behind the turret";
        } else if (usingMemory && aimByField) {
            status = "AIMING BY ODOMETRY (tag not in view)";
        } else if (usingMemory) {
            status = "Tag " + targetId + " hidden: pointing where it was";
        } else if (tag == null) {
            status = scanPasses >= SCAN_PASSES
                    ? "Tag " + targetId + " not found. Press A to scan again" : "Waiting for tag " + targetId;
        } else if (!following) {
            status = "NOT MOVING: press A";
        } else if (Math.abs(aimAngle - cameraAngle()) < 1.5) {
            status = "Lined up, holding still";
        } else {
            status = "FOLLOWING";
        }
        telemetry.addData("STATUS", status);
        showHardware();
        telemetry.addData("Tuning", "KP %.4f (D-pad left/right)   KD %.4f (stick clicks)   step %.4f (START)",
                kp, kd, STEP_SIZES[stepIndex]);
        if (crServo != null) {
            // Block turning past the cable limit.
            boolean atLimit = Math.abs(turnEstimateDeg) >= MAX_TURN_DEG
                    && power * turnEstimateDeg > 0;
            double safePower = atLimit ? 0 : power;
            crServo.setPower(safePower);
            telemetry.addData("Servo power", "%.3f", safePower);
            telemetry.addData("Turned (estimate)", "%.0f deg", turnEstimateDeg);
            if (atLimit) {
                telemetry.addLine("CABLE LIMIT: straighten the cable, then press Y");
            }
        } else if (posServo != null) {
            telemetry.addData("Servo position", "%.3f", position);
        }
        telemetry.addData("Following", following ? "ON" : "off (press A)");
        telemetry.addData("Direction", direction);
        telemetry.addData("Camera angle", "%.0f deg right%s", cameraAngle(), crServo != null ? " (estimate)" : "");
        telemetry.addData("Angle learning", learnMessage);
        telemetry.addData("Remembered tag", haveMemory
                ? String.format("%.0f deg right", rememberedAngle()) : "none yet");
        showField();
        telemetry.addData("Odometry", pinpoint != null ? "Pinpoint: remembers the spot while driving"
                : imu != null ? "hub gyro only: add pinpoint to remember the spot while driving"
                : "NOT FOUND: memory ignores robot turns");
        telemetry.update();
    }

    /** Gamepad 2: spins the shooter, and saves which speed works at which distance. */
    private void updateShooter(boolean aimed) {
        double change = 0;
        if (gamepad2.dpad_up && !last2Up) change += 25;
        if (gamepad2.dpad_down && !last2Down) change -= 25;
        if (gamepad2.dpad_right && !last2Right) change += 100;
        if (gamepad2.dpad_left && !last2Left) change -= 100;
        double aimChange = 0;
        if (gamepad2.left_stick_button && !last2AimLeft) aimChange -= 0.5;
        if (gamepad2.right_stick_button && !last2AimRight) aimChange += 0.5;
        if (gamepad2.back && !last2Back) leadOn = !leadOn && pinpoint != null;
        last2AimLeft = gamepad2.left_stick_button;
        last2AimRight = gamepad2.right_stick_button;
        last2Back = gamepad2.back;
        boolean save = gamepad2.a && !last2A;
        boolean delete = gamepad2.b && !last2B;
        boolean swap = gamepad2.left_bumper && !last2Bumper;
        last2Up = gamepad2.dpad_up;
        last2Down = gamepad2.dpad_down;
        last2Right = gamepad2.dpad_right;
        last2Left = gamepad2.dpad_left;
        last2A = gamepad2.a;
        last2B = gamepad2.b;
        last2Bumper = gamepad2.left_bumper;

        if (swap) {
            autoSpeed = !autoSpeed;
        }
        if (shots.isEmpty() || lastGoodInches < 0) {
            autoSpeed = autoSpeed && !shots.isEmpty();
        }
        boolean useSaved = autoSpeed && rangeInches > 0;
        double target = useSaved ? valueFor(shots, rangeInches) : manualTps;
        aimOffset = useSaved ? valueFor(aims, rangeInches) : manualAim;
        if (change != 0 || aimChange != 0) {
            manualTps = Range.clip(target + change, 0, SHOOTER_MAX_TPS);   // start from the values in use now
            manualAim = Range.clip(aimOffset + aimChange, -15, 15);
            autoSpeed = false;
            target = manualTps;
            aimOffset = manualAim;
        }
        if (save) {
            if (smoothInches <= 0) {
                shotMessage = "NOT saved: the camera must see the tag";
            } else {
                removeNear(smoothInches, SAME_SPOT_INCHES);
                shots.put(smoothInches, target);
                aims.put(smoothInches, aimOffset);
                shotMessage = String.format("Saved: %.0f in -> %.0f, aim %+.1f", smoothInches, target, aimOffset);
                saveShots();
            }
        }
        if (delete && lastGoodInches > 0) {
            shotMessage = removeNear(lastGoodInches, 12) ? "Deleted the nearest shot" : "No saved shot near here";
            saveShots();
        }

        boolean autoFire = gamepad2.right_bumper;
        boolean spin = gamepad2.right_trigger > 0.3 || autoFire;
        double measured = 0;
        if (shooter != null) {
            measured = SHOOTER_ENCODER_SIGN * shooter.getVelocity();
            shooter.setPower(spin
                    ? Range.clip((SHOOTER_F * target + SHOOTER_P * (target - measured)) / 32767.0, 0, 1) : 0);
        }
        boolean ready = shooter != null && spin && aimed && Math.abs(target - measured) < SHOOTER_READY_TPS;
        if (!ready) {
            readySince = -1;
        } else if (readySince < 0) {
            readySince = getRuntime();
        }
        boolean feed = gamepad2.y || (autoFire && ready && getRuntime() - readySince > 0.15);
        if (windmill != null) {
            windmill.setPosition(feed ? WINDMILL_FEED : gamepad2.x ? WINDMILL_REVERSE : WINDMILL_REST);
        }

        telemetry.addData("Aim", "%+.1f deg from the tag   Shoot while moving: %s", aimOffset, leadOn ? "ON" : "off");
        telemetry.addData("Shooter", shooter == null ? "NOT FOUND: add a motor named " + SHOOTER_NAME
                : String.format("%s %.0f, now %.0f%s", autoSpeed ? "AUTO" : "MANUAL", target, measured,
                        ready ? "   READY TO SHOOT" : ""));
        StringBuilder list = new StringBuilder();
        for (Map.Entry<Double, Double> e : shots.entrySet()) {
            list.append(String.format("%.0fin=%.0f(%+.1f)  ", e.getKey(), e.getValue(), aims.get(e.getKey())));
        }
        telemetry.addData("Saved shots", list.length() > 0 ? list.toString() : "none (gamepad 2 A = save)");
        if (!shotMessage.isEmpty()) {
            telemetry.addData("Shot note", shotMessage);
        }
    }

    /** The saved speed or aim for this distance: in between two saved shots it uses a value in between. */
    private static double valueFor(TreeMap<Double, Double> saved, double inches) {
        Map.Entry<Double, Double> below = saved.floorEntry(inches);
        Map.Entry<Double, Double> above = saved.ceilingEntry(inches);
        if (below == null) {
            return above.getValue();
        }
        if (above == null || above.getKey().equals(below.getKey())) {
            return below.getValue();
        }
        double part = (inches - below.getKey()) / (above.getKey() - below.getKey());
        return below.getValue() + part * (above.getValue() - below.getValue());
    }

    private boolean removeNear(double inches, double within) {
        Double nearest = null;
        for (Double d : shots.keySet()) {
            if (Math.abs(d - inches) <= within
                    && (nearest == null || Math.abs(d - inches) < Math.abs(nearest - inches))) {
                nearest = d;
            }
        }
        if (nearest == null) {
            return false;
        }
        shots.remove(nearest);
        aims.remove(nearest);
        return true;
    }

    private void saveShots() {
        StringBuilder text = new StringBuilder();
        for (Map.Entry<Double, Double> e : shots.entrySet()) {
            text.append(e.getKey()).append(" ").append(e.getValue()).append(" ")
                    .append(aims.get(e.getKey())).append("\n");
        }
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(SHOTS_FILE), text.toString());
        } catch (RuntimeException e) {
            shotMessage += " (could not write the file)";
        }
    }

    private void loadShots() {
        try {
            String text = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(SHOTS_FILE));
            for (String line : text.trim().split("\n")) {
                String[] v = line.trim().split("\\s+");
                if (v.length >= 2) {
                    double inches = Double.parseDouble(v[0]);
                    double tps = Double.parseDouble(v[1]);
                    double aim = v.length > 2 ? Double.parseDouble(v[2]) : 0;
                    shots.put(inches, tps);
                    aims.put(inches, aim);
                }
            }
        } catch (RuntimeException e) {
            // Nothing saved yet.
        }
    }

    /** How fast the servo turns at this power, in degrees per second. */
    private double servoSpeed(double p) {
        int i = p >= 0 ? 0 : 1;
        double v = gain[i] * Math.max(0, Math.abs(p) - dead[i]);
        return p >= 0 ? v : -v;
    }

    private void startLearnPhase(int phase) {
        learnPhase = phase;
        learnPhaseStart = getRuntime();
        learnSum = 0;
        learnSamples = 0;
    }

    /** One step of learn mode. Returns the servo power to use. */
    private double learn(SeenTag tag) {
        double now = getRuntime();
        double t = now - learnPhaseStart;
        if (now - lastSeenSeconds > 0.6) {
            learning = false;
            learnMessage = "lost the tag. Move it 3+ feet away, then press BACK";
            return 0;
        }
        if (learnPhase == 2) {                               // turning
            if (t < learnOnSeconds) {
                return learnSide * learnPower;
            }
            learnOnSeconds = t;                              // the time it was really on
            learnTurned = true;
            startLearnPhase(0);
            return 0;
        }
        if (learnPhase == 0) {                               // let it stop, and let the picture catch up
            if (t > LEARN_SETTLE_SEC) {
                startLearnPhase(1);
            }
            return 0;
        }
        if (tag != null) {                                   // measuring
            learnSum += tag.tx;
            learnSamples++;
        }
        if (t < LEARN_MEASURE_SEC || learnSamples == 0) {
            return 0;
        }
        double tx = learnSum / learnSamples;
        int limit = LEARN_POWERS.length * LEARN_REPEATS;
        if (learnTurned) {
            // Turning the camera right moves the tag left. "moved" is in the direction the servo was told to go.
            double moved = (learnTxBefore - tx) * direction * learnSide;
            int i = learnSide > 0 ? 0 : 1;
            turnEstimateDeg = learnTurnBefore + learnSide * moved;
            if (learnCount[i] < limit) {
                learnSpeed[i][learnCount[i]++] = moved / learnOnSeconds;
            }
            if (learnCount[0] >= limit && learnCount[1] >= limit) {
                learning = false;
                finishLearning();
                return 0;
            }
        }
        // Turn toward the middle of the picture; from the middle, go the other way than last time.
        learnSide = Math.abs(tx) > 6 ? (tx > 0 ? direction : -direction) : -learnSide;
        int i = learnSide > 0 ? 0 : 1;
        learnPower = LEARN_POWERS[learnCount[i] % LEARN_POWERS.length];
        learnOnSeconds = LEARN_TURN_DEG / (FULL_SPEED_DEG_PER_SEC * learnPower);
        learnTxBefore = tx;
        learnTurnBefore = turnEstimateDeg;
        startLearnPhase(2);
        return learnSide * learnPower;
    }

    /** Fits speed = gain * (power - dead) for each direction and saves it on the Control Hub. */
    private void finishLearning() {
        double[] newGain = new double[2];
        double[] newDead = new double[2];
        for (int i = 0; i < 2; i++) {
            double n = 0, sp = 0, sv = 0, spp = 0, spv = 0;
            for (int k = 0; k < learnSpeed[i].length; k++) {
                double p = LEARN_POWERS[k % LEARN_POWERS.length];
                double v = learnSpeed[i][k];
                if (v > 5) {                                 // ignore turns where it did not really move
                    n++; sp += p; sv += v; spp += p * p; spv += p * v;
                }
            }
            double slope = n >= 3 ? (n * spv - sp * sv) / Math.max(n * spp - sp * sp, 1e-9) : 0;
            double zero = slope > 0 ? (sp / n) - (sv / n) / slope : -1;
            if (slope < 100 || slope > 5000 || zero < 0 || zero > 0.045) {
                slope = n > 0 ? spv / spp : 0;               // simple fit through zero
                zero = 0;
            }
            if (slope < 100 || slope > 5000) {
                learnMessage = "did not work: the camera hardly moved. Nothing saved";
                return;
            }
            newGain[i] = slope;
            newDead[i] = zero;
        }
        gain[0] = newGain[0];
        gain[1] = newGain[1];
        dead[0] = newDead[0];
        dead[1] = newDead[1];
        learnMessage = learnedText(saveLearned() ? "LEARNED and saved" : "LEARNED, but could not save");
    }

    /** Saves the servo's speeds and direction, so the next start needs no direction check. */
    private boolean saveLearned() {
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(LEARN_FILE),
                    gain[0] + " " + dead[0] + " " + gain[1] + " " + dead[1] + " " + direction
                            + (crServo != null ? " continuous" : " standard"));
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }

    private void loadLearned() {
        try {
            String[] v = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(LEARN_FILE)).trim().split("\\s+");
            double g0 = Double.parseDouble(v[0]);
            double d0 = Double.parseDouble(v[1]);
            double g1 = Double.parseDouble(v[2]);
            double d1 = Double.parseDouble(v[3]);
            if (g0 >= 100 && g0 <= 5000 && g1 >= 100 && g1 <= 5000) {
                gain[0] = g0;
                dead[0] = d0;
                gain[1] = g1;
                dead[1] = d1;
                boolean learned = g0 != FULL_SPEED_DEG_PER_SEC || g1 != FULL_SPEED_DEG_PER_SEC;
                if (learned) {
                    learnMessage = learnedText("using saved values");
                }
                if (v.length > 5 && v[5].equals(crServo != null ? "continuous" : "standard")) {
                    direction = Double.parseDouble(v[4]) < 0 ? -1 : 1;
                    calibrated = true;
                }
            }
        } catch (RuntimeException e) {
            // Nothing saved yet: keep the starting values.
        }
    }

    private String learnedText(String start) {
        return String.format("%s (%.0f / %.0f deg per sec)", start, gain[0], gain[1]);
    }

    /** Which way the camera points, in degrees right of where it started. */
    private double cameraAngle() {
        return direction * servoDegrees();
    }

    /** How far the servo has turned: an estimate in continuous mode, the commanded angle in standard mode. */
    private double servoDegrees() {
        return crServo != null ? turnEstimateDeg : (position - 0.5) * SERVO_RANGE_DEG;
    }

    /** Where the tag should be now. If the robot turned left, the tag is farther to the right. */
    private double rememberedAngle() {
        if (tagSpotKnown) {
            return angleTo(tagX - turretX(xNow, yawNow), tagY - turretY(yNow, yawNow));
        }
        return memoryAngle + AngleUnit.normalizeDegrees(yawNow - memoryYaw);
    }

    /** The direction of a spot, in degrees right of the turret's straight ahead. */
    private double angleTo(double dx, double dy) {
        return AngleUnit.normalizeDegrees(yawNow + turretFaces - Math.toDegrees(Math.atan2(dy, dx)));
    }

    private double turretX(double x, double yaw) {
        double a = Math.toRadians(yaw);
        return x + TURRET_FORWARD_INCHES * Math.cos(a) - TURRET_LEFT_INCHES * Math.sin(a);
    }

    private double turretY(double y, double yaw) {
        double a = Math.toRadians(yaw);
        return y + TURRET_FORWARD_INCHES * Math.sin(a) + TURRET_LEFT_INCHES * Math.cos(a);
    }

    /** Tells the Pinpoint where the robot is on the field (Pedro coordinates). */
    private void setFieldPosition(double x, double y, double degrees, String source) {
        if (pinpoint == null) {
            return;
        }
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, degrees));
        xNow = x;
        yNow = y;
        yawNow = degrees;
        historyCount = 0;
        fieldKnown = true;
        fieldSource = source;
    }

    /** Aims at the saved field spot of the target tag, if the robot's position is known. */
    private void useFieldSpot() {
        double[] spot = fieldSpots.get(targetId);
        if (spot == null || !fieldKnown || pinpoint == null || (crServo != null && !calibrated)) {
            return;
        }
        tagX = spot[0];
        tagY = spot[1];
        tagRise = spot[2];
        tagSpotKnown = true;
        haveMemory = true;
        aimByField = true;
    }

    private void showField() {
        telemetry.addData("Field position", pinpoint == null ? "add pinpoint to the configuration"
                : !fieldKnown ? fieldSource
                : String.format("x %.1f  y %.1f  h %.0f  (%s)", xNow, yNow, yawNow, fieldSource));
        double[] spot = fieldSpots.get(targetId);
        telemetry.addData("Target " + targetId, spot == null ? "field spot not saved: see the tag, pull LEFT TRIGGER"
                : String.format("saved at x %.1f  y %.1f", spot[0], spot[1]));
        telemetry.addData("Turret straight ahead", turretFaces == 0 ? "robot's FRONT" : "robot's BACK");
        if (!fieldNote.isEmpty()) {
            telemetry.addData("Field note", fieldNote);
        }
    }

    private void saveTuning() {
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(TUNE_FILE), kp + " " + kd);
        } catch (RuntimeException e) {
            // Not saved: the numbers in the code are used next time.
        }
    }

    private void loadTuning() {
        try {
            String[] v = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(TUNE_FILE)).trim().split("\\s+");
            double p = Double.parseDouble(v[0]);
            double d = Double.parseDouble(v[1]);
            if (p > 0 && p <= 0.2 && d >= 0 && d <= 0.05) {
                kp = p;
                kd = d;
            }
        } catch (RuntimeException e) {
            // Nothing saved yet.
        }
    }

    private void saveField() {
        StringBuilder text = new StringBuilder("faces ").append(turretFaces).append("\n");
        for (Map.Entry<Integer, double[]> e : fieldSpots.entrySet()) {
            double[] v = e.getValue();
            text.append(e.getKey()).append(" ").append(v[0]).append(" ").append(v[1]).append(" ").append(v[2]).append("\n");
        }
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(FIELD_FILE), text.toString());
        } catch (RuntimeException e) {
            fieldNote = "could not write the file";
        }
    }

    private void loadField() {
        try {
            String text = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(FIELD_FILE));
            for (String line : text.trim().split("\n")) {
                String[] v = line.trim().split("\\s+");
                if (v.length == 2 && v[0].equals("faces")) {
                    turretFaces = Double.parseDouble(v[1]);
                } else if (v.length == 4) {
                    fieldSpots.put(Integer.parseInt(v[0]), new double[]{Double.parseDouble(v[1]),
                            Double.parseDouble(v[2]), Double.parseDouble(v[3])});
                }
            }
        } catch (RuntimeException e) {
            // Nothing saved yet.
        }
    }

    /** Works out where to point the shooter, and how far the shot is. */
    private void updateAim(boolean seesTag) {
        double angle = rememberedAngle();
        rangeInches = seesTag ? smoothInches : lastGoodInches;
        if (tagSpotKnown) {
            double dx = tagX - turretX(xNow, yawNow);
            double dy = tagY - turretY(yNow, yawNow);
            if (leadOn) {
                // The shot keeps the robot's motion, so aim at where the tag will seem to be when it lands.
                dx -= vxNow * SHOT_FLIGHT_SEC;
                dy -= vyNow * SHOT_FLIGHT_SEC;
                double lead = AngleUnit.normalizeDegrees(angleTo(dx, dy) - angle);
                angle += Range.clip(lead, -MAX_LEAD_DEG, MAX_LEAD_DEG);
            }
            if (leadOn || !seesTag) {
                rangeInches = Math.hypot(Math.hypot(dx, dy), tagRise);
            }
        }
        aimAngle = angle + aimOffset;
    }

    /** Reads the Pinpoint if there is one, or else just the hub's gyro. */
    private void readRobotPosition() {
        if (pinpoint != null) {
            pinpoint.update();
            double x = pinpoint.getPosX(DistanceUnit.INCH);
            double y = pinpoint.getPosY(DistanceUnit.INCH);
            double heading = pinpoint.getHeading(AngleUnit.DEGREES);
            double vx = pinpoint.getVelX(DistanceUnit.INCH);
            double vy = pinpoint.getVelY(DistanceUnit.INCH);
            if (!Double.isNaN(x + y + heading + vx + vy)) {      // skip a bad reading
                xNow = x;
                yNow = y;
                yawNow = heading;
                vxNow = vx;
                vyNow = vy;
            }
        } else {
            yawNow = imu != null ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) : 0;
        }
    }

    private void forgetTag() {
        haveMemory = false;
        tagSpotKnown = false;
        aimByField = false;
        lastGoodInches = -1;
        groupOffset.clear();
    }

    /** Points at the remembered direction, looks a little to each side, then waits there. */
    private void goToMemory() {
        if (aimByField) {
            followPd(aimAngle);   // odometry keeps this right while driving
            return;
        }
        double now = getRuntime();
        double target = rememberedAngle();
        if (arrivedSeconds >= 0 && Math.abs(AngleUnit.normalizeDegrees(yawNow - arrivedYaw)) > 15) {
            arrivedSeconds = -1;                       // the robot turned: go back and look again
        }
        if (arrivedSeconds < 0 && Math.abs(target - cameraAngle()) < MEMORY_DEADBAND_DEG) {
            arrivedSeconds = now;
            arrivedYaw = yawNow;
        }
        double t = now - arrivedSeconds - 0.5;
        if (arrivedSeconds >= 0 && t >= LOOKS * LOOK_PERIOD_SEC && scanPasses < SCAN_PASSES) {
            scan();
            return;
        }
        if (arrivedSeconds >= 0 && t > 0 && t < LOOKS * LOOK_PERIOD_SEC) {
            target += LOOK_DEG * Math.sin(2 * Math.PI * t / LOOK_PERIOD_SEC);
        }

        pointAt(target, MEMORY_KP, MEMORY_MAX_POWER, MEMORY_DEADBAND_DEG);
    }

    /** Sweeps from one side to the other and back, never past SCAN_LIMIT_DEG. */
    private void scan() {
        if (posServo != null) {
            scanning = true;
            double limit = SCAN_LIMIT_DEG / SERVO_RANGE_DEG;
            double low = Math.max(0.5 - limit, MIN_POSITION);
            double high = Math.min(0.5 + limit, MAX_POSITION);
            position = Range.clip(position + scanSide * 0.004, low, high);
            posServo.setPosition(position);
            if (position <= low || position >= high) {
                scanSide = position >= high ? -1 : 1;
            }
            return;
        }
        if (crServo == null || scanPasses >= SCAN_PASSES) {
            return;
        }
        scanning = true;
        if (turnEstimateDeg * scanSide >= SCAN_LIMIT_DEG) {
            scanSide = -scanSide;
            scanPasses++;
            scanPauseUntil = getRuntime() + SCAN_PAUSE_SEC;
        }
        power = getRuntime() < scanPauseUntil ? 0 : scanSide * SCAN_POWER;
    }

    /** If the target is behind the turret, wait at the nearest end instead of swinging back and forth. */
    private double reachable(double target) {
        if (Math.abs(target) <= MAX_TURN_DEG) {
            return target;
        }
        return cameraAngle() < 0 ? -(MAX_TURN_DEG - 5) : MAX_TURN_DEG - 5;
    }

    /**
     * The PD controller. The error is where the turret should point minus where it points now, corrected
     * for the camera's delay, so it does not chase an old picture.
     */
    private void followPd(double target) {
        if (crServo == null) {
            pointAt(target, 0, 0, ANGLE_TOLERANCE);      // a standard servo holds its own position
            return;
        }
        double now = getRuntime();
        double error = reachable(target) - cameraAngle();
        double dt = now - pdLastSeconds;
        double pTerm = kp * error;
        double dTerm = 0;
        if (pdLastSeconds >= 0 && dt > 0.001 && dt < 0.1) {   // after a gap, skip D so it does not jump
            dTerm = kd * (error - pdLastError) / dt;
        }
        pdLastError = error;
        pdLastSeconds = now;
        power = Math.abs(error) < ANGLE_TOLERANCE ? 0
                : direction * Range.clip(pTerm + dTerm, -MAX_POWER, MAX_POWER);
    }

    /** Turns the camera toward an angle: fast when far away, gently when close, still when close enough. */
    private void pointAt(double target, double gainP, double maxPower, double deadband) {
        target = reachable(target);
        double error = target - cameraAngle();
        if (crServo != null) {
            power = Math.abs(error) < deadband ? 0
                    : direction * Range.clip(gainP * error + Math.signum(error) * MIN_POWER, -maxPower, maxPower);
        } else if (posServo != null && Math.abs(error) >= deadband) {
            position += direction * Range.clip(STEP_FRACTION * error, -1.5, 1.5) / SERVO_RANGE_DEG;
            position = Range.clip(position, MIN_POSITION, MAX_POSITION);
            posServo.setPosition(position);
        }
    }

    /** Turns gently, a little harder each moment, until the tag moves in the picture. Returns the power to use. */
    private double calibrate(SeenTag tag) {
        if (!following || calFailed) {
            return 0;
        }
        double now = getRuntime();
        if (calStartSeconds < 0) {
            if (tag == null) {
                calSeenSeconds = -1;
            } else if (calSeenSeconds < 0) {
                calSeenSeconds = now;
            } else if (now - calSeenSeconds > CAL_SETTLE_SEC) {
                calStartSeconds = now;
                calStartTx = tag.tx;
            }
            return 0;
        }

        // If the tag just left the picture, use the last place it was seen.
        double moved = (tag != null ? tag.tx : lastTx) - calStartTx;
        double needed = tag != null ? CAL_MOVE_DEG : CAL_MOVE_DEG / 2;
        if (Math.abs(moved) >= needed) {
            // Positive power should turn the camera right, which moves the tag left (tx goes down).
            direction = moved * calSide < 0 ? 1 : -1;
            calibrated = true;
            calStartSeconds = -1;
            saveLearned();
            memoryAngle = cameraAngle() + (tag != null ? tag.tx : lastTx);
            memoryYaw = yawNow;
            haveMemory = true;
            tagSpotKnown = false;
            return 0;
        }
        if (tag == null && now - lastSeenSeconds > LOST_WAIT_SEC) {
            calStartSeconds = -1;         // lost it too early: start over and push the other way
            calSeenSeconds = -1;
            calSide = -calSide;
            return 0;
        }
        double t = now - calStartSeconds;
        if (t > CAL_TIMEOUT_SEC) {
            calFailed = true;
            return 0;
        }
        return calSide * (CAL_START_POWER + CAL_RAMP_PER_SEC * t);
    }

    /** Runs once for each new camera frame: works out where the tag is. */
    private void onNewFrame(SeenTag tag, double tx, LLResult result) {
        boolean sameTag = tag.id == lockedId && lastFrameTime >= 0;
        double inches = tag.inches;
        smoothInches = (sameTag && smoothInches > 0) ? 0.7 * smoothInches + 0.3 * inches : inches;
        smoothFloor = (sameTag && smoothFloor > 0) ? 0.7 * smoothFloor + 0.3 * tag.floorInches : tag.floorInches;

        if (calibrated || crServo == null) {
            // The picture is a little old. Use where the camera pointed when it was taken.
            double delay = (result.getCaptureLatency() + result.getTargetingLatency()
                    + result.getStaleness()) / 1000.0 + EXTRA_DELAY_SEC;
            double taken = getRuntime() - delay;
            double turn = servoDegrees();
            double yaw = yawNow;
            double x = xNow;
            double y = yNow;
            for (int k = historyCount - 1; k >= 0 && k >= historyCount - HISTORY; k--) {
                turn = pastTurn[k % HISTORY];
                yaw = pastYaw[k % HISTORY];
                x = pastX[k % HISTORY];
                y = pastY[k % HISTORY];
                if (pastTime[k % HISTORY] <= taken) {
                    break;
                }
            }
            memoryAngle = direction * turn + tx;
            memoryYaw = yaw;
            haveMemory = true;

            // If turning right makes the tag move right in the picture, the saved direction is wrong
            // (for example, the servo was remounted). Do the direction check again.
            double pictureAngle = memoryAngle - tx;
            double turned = pictureAngle - lastPictureAngle;
            lastPictureAngle = pictureAngle;
            if (sameTag && !learning && Math.abs(turned) > 0.7) {
                double ratio = (tx - lastTx) / turned;        // about -1 when right, about +1 when wrong
                wrongWay = ratio > 0.4 ? wrongWay + 1 : Math.max(0, wrongWay - 1);
                if (wrongWay >= 4) {
                    wrongWay = 0;
                    if (crServo != null) {
                        calibrated = false;
                        zeroGood = false;
                    } else {
                        direction = -direction;
                        saveLearned();
                    }
                    calStartSeconds = -1;
                    calSeenSeconds = -1;
                    forgetTag();
                }
            } else if (!sameTag) {
                lastPictureAngle = pictureAngle;
            }
            if (pinpoint != null && haveMemory) {
                double toTag = Math.toRadians(yaw + turretFaces - memoryAngle);
                tagX = turretX(x, yaw) + smoothFloor * Math.cos(toTag);
                tagY = turretY(y, yaw) + smoothFloor * Math.sin(toTag);
                tagRise = Math.sqrt(Math.max(0, smoothInches * smoothInches - smoothFloor * smoothFloor));
                tagSpotKnown = true;
            }
        }

        lockedId = tag.id;
        lastTx = tx;
        lastFrameTime = result.getTimestamp();
    }

    /** Where the target tag is in the picture. */
    private static class SeenTag {
        final int id;
        final double tx;            // degrees right of the middle of the picture
        final double inches;        // straight line from the lens
        final double floorInches;   // the same distance measured along the floor
        final int standIn;          // the tag really used, or 0 if the target itself is visible

        SeenTag(int id, double tx, double inches, double floorInches, int standIn) {
            this.id = id;
            this.tx = tx;
            this.inches = inches;
            this.floorInches = floorInches;
            this.standIn = standIn;
        }
    }

    /** Finds the target tag. If it is blocked, works out where it is from another tag in its group. */
    private SeenTag chooseTag(LLResult result) {
        LLResultTypes.FiducialResult target = null;
        for (LLResultTypes.FiducialResult t : result.getFiducialResults()) {
            if (t.getFiducialId() == targetId) {
                target = t;
            }
        }
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult t : result.getFiducialResults()) {
            int id = t.getFiducialId();
            if (id == targetId || id < MIN_TAG_ID || id > MAX_TAG_ID
                    || (id - MIN_TAG_ID) / 4 != (targetId - MIN_TAG_ID) / 4) {
                continue;
            }
            if (target != null) {
                // Both are visible: learn how far apart they are.
                double side = sidewaysInches(target) - sidewaysInches(t);
                double extra = distanceInches(target) - distanceInches(t);
                double[] old = groupOffset.get(id);
                groupOffset.put(id, old == null ? new double[]{side, extra}
                        : new double[]{0.9 * old[0] + 0.1 * side, 0.9 * old[1] + 0.1 * extra});
            } else if (best == null || Math.abs(t.getTargetXDegrees()) < Math.abs(best.getTargetXDegrees())) {
                best = t;
            }
        }
        if (target != null) {
            return new SeenTag(targetId, target.getTargetXDegrees(), distanceInches(target), floorInches(target), 0);
        }
        if (best == null || learning || (crServo != null && !calibrated)) {
            return null;
        }
        double[] offset = groupOffset.get(best.getFiducialId());
        double side = offset != null ? offset[0] : 0;
        double extra = offset != null ? offset[1] : 0;
        double floor = floorInches(best);
        double tx = Math.toDegrees(Math.atan2(sidewaysInches(best) + side, Math.max(floor, 1)));
        return new SeenTag(targetId, tx, distanceInches(best) + extra, floor + extra, best.getFiducialId());
    }

    private double sidewaysInches(LLResultTypes.FiducialResult t) {
        return floorInches(t) * Math.tan(Math.toRadians(t.getTargetXDegrees()));
    }

    /** Straight-line distance from the camera lens to the center of the tag. */
    private double distanceInches(LLResultTypes.FiducialResult t) {
        Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
        return Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    }

    /** Distance along the floor. In camera space x is right, y is down and z is forward. */
    private double floorInches(LLResultTypes.FiducialResult t) {
        Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
        double tilt = Math.toRadians(CAMERA_TILT_DEG);
        return Math.hypot(p.x, p.z * Math.cos(tilt) + p.y * Math.sin(tilt));
    }

    @Override
    public void stop() {
        if (crServo != null) {
            crServo.setPower(0);
        }
        setLight(LIGHT_OFF);
        if (tuned) {
            saveTuning();
        }
        if (shooter != null) {
            shooter.setPower(0);
        }
        if (windmill != null) {
            windmill.setPosition(WINDMILL_REST);
        }
        checking = false;
        if (limelight != null) {
            limelight.stop();
        }
    }
}
