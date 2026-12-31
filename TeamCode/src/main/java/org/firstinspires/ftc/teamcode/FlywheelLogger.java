package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * FLYWHEEL LOGGER - practice only. The wheels do not drive: place the robot by hand.
 *
 * Question it answers: "Was the flywheel at the right speed when each ball was shot?"
 *
 * Controls (gamepad1):
 *   Right trigger (hold) - spin the flywheel at the target speed (same control as TeleOpCode)
 *   A (hold)             - windmill feeds       X (hold) - windmill backs out
 *   Y                    - switch shooting spot (AUDIENCE / REAR)
 *   Right bumper         - new load (the next ball is ball 1)
 *   D-pad UP / DOWN      - mark the oldest unmarked shot as HIT / MISS
 *   D-pad LEFT           - the oldest unmarked shot was not a real shot
 *
 * How it finds a shot: a ball takes energy from the flywheel, so the speed drops suddenly.
 *
 * Files, in /sdcard/FIRST/FlywheelLogs on the Control Hub:
 *   <time>_shots.csv - one row per shot       <time>_speed.csv - speed on every loop
 */
@TeleOp(name = "Flywheel Logger", group = "Testing")
public class FlywheelLogger extends LinearOpMode {

    // ---- Keep these the same as TeleOpOnMain ----
    private static final double TARGET_TPS = 1200;      // ticks/sec
    private static final double P = 76.545;
    private static final double F = 12.6;
    private static final double ENCODER_SIGN = -1.0;    // the shooter encoder counts backwards
    private static final double BOOST_TIME = 0.21;      // seconds of full power at the start
    private static final double WRITE_EPSILON = 0.01;
    private static final double WINDMILL_FEED = 0.0, WINDMILL_REST = 0.5, WINDMILL_REVERSE = 1.0;

    // ---- Logger settings ----
    private static final double TOLERANCE_TPS = 60;     // "at speed" = within this of target (same as the autos)
    private static final double SHOT_DROP_TPS = 80;     // TUNE: a sudden drop this big counts as a shot
    private static final double SHOT_END_RISE_TPS = 30; // speed climbing this much means the ball has left
    private static final double SPIN_UP_TIME = 0.8;     // TUNE: ignore this long after the trigger press

    private static class Shot {
        int number, ball;
        String spot, result = "unmarked";
        boolean feeding;
        double time, before, lowest, battery;
        double recovery = Double.NaN;                   // stays blank if it never got back to speed
    }

    private DcMotorEx shooter;
    private Servo windmill;
    private VoltageSensor battery;
    private List<LynxModule> hubs;

    private final ElapsedTime clock = new ElapsedTime();
    private final List<Shot> shots = new ArrayList<>();
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();  // last 0.2 s of {time, speed}
    private Shot dipping = null;      // speed is still falling from this shot
    private Shot recovering = null;   // waiting for the flywheel to get back to speed

    private double power = 0, volts = 0, pressTime = 0, lastVolts = -1, lastScreen = -1;
    private boolean spinning = false;
    private int ball = 1;
    private String spot = "AUDIENCE";

    // Speed accuracy while holding speed (after spin-up)
    private long samples = 0, samplesAtSpeed = 0;
    private double errorSum = 0;

    private File shotsFile;
    private String fileError = null;

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();
        windmill = hardwareMap.get(Servo.class, "servo_3");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Keep hands clear of the flywheel. Press START to begin.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        File folder = new File(AppUtil.FIRST_FOLDER, "FlywheelLogs");
        folder.mkdirs();
        String name = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
        shotsFile = new File(folder, name + "_shots.csv");

        clock.reset();
        try (BufferedWriter speedLog = new BufferedWriter(new FileWriter(new File(folder, name + "_speed.csv")))) {
            speedLog.write("time_s,target_tps,actual_tps,error_tps,power,battery_v,feeding,phase\n");
            boolean lastY = false, lastBumper = false, lastUp = false, lastDown = false, lastLeft = false;

            while (opModeIsActive()) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                double now = clock.seconds();
                double tps = ENCODER_SIGN * shooter.getVelocity();
                if (now - lastVolts > 0.25) {
                    volts = battery.getVoltage();
                    lastVolts = now;
                }

                // Read each button once, and act only on a new press
                boolean y = gamepad1.y, bumper = gamepad1.right_bumper;
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, left = gamepad1.dpad_left;
                if (y && !lastY) spot = spot.equals("AUDIENCE") ? "REAR" : "AUDIENCE";
                if (bumper && !lastBumper) ball = 1;
                if (up && !lastUp) mark("hit");
                if (down && !lastDown) mark("miss");
                if (left && !lastLeft) mark("not_a_shot");
                lastY = y; lastBumper = bumper; lastUp = up; lastDown = down; lastLeft = left;

                boolean feeding = gamepad1.a;
                windmill.setPosition(feeding ? WINDMILL_FEED : gamepad1.x ? WINDMILL_REVERSE : WINDMILL_REST);

                String phase = updateShooter(now, tps);
                if (phase.equals("hold")) {
                    samples++;
                    errorSum += Math.abs(TARGET_TPS - tps);
                    if (Math.abs(TARGET_TPS - tps) <= TOLERANCE_TPS) samplesAtSpeed++;
                    findShots(now, tps, feeding);
                } else {
                    recent.clear();
                    dipping = null;
                    recovering = null;
                }

                if (!phase.equals("off")) {
                    speedLog.write(String.format(Locale.US, "%.3f,%.0f,%.0f,%.0f,%.3f,%.2f,%d,%s\n",
                            now, TARGET_TPS, tps, TARGET_TPS - tps, power, volts, feeding ? 1 : 0, phase));
                }
                if (now - lastScreen > 0.2) {
                    showScreen(tps);
                    lastScreen = now;
                }
            }
        } catch (IOException e) {
            fileError = e.getMessage();
        } finally {
            shooter.setPower(0);
            windmill.setPosition(WINDMILL_REST);
            saveShots();
        }

        // If the log file failed, stay on screen long enough to read why
        while (fileError != null && opModeIsActive()) {
            telemetry.addData("LOG FILE ERROR", fileError);
            telemetry.update();
            sleep(200);
        }
    }

    /** Same control as TeleOpCode: a short full-power boost, then P + F speed control. */
    private String updateShooter(double now, double tps) {
        if (gamepad1.right_trigger < 0.5) {
            spinning = false;
            setPower(0);
            return "off";
        }
        if (!spinning) {
            spinning = true;
            pressTime = now;
        }
        if (now - pressTime < BOOST_TIME) {
            setPower(1);
        } else {
            setPower(Range.clip((F * TARGET_TPS + P * (TARGET_TPS - tps)) / 32767.0, 0.0, 1.0));
        }
        return now - pressTime < SPIN_UP_TIME ? "spin_up" : "hold";
    }

    private void setPower(double newPower) {
        boolean exact = newPower == 0 || newPower == 1;
        if (Math.abs(newPower - power) > WRITE_EPSILON || (exact && newPower != power)) {
            shooter.setPower(newPower);
            power = newPower;
        }
    }

    /** Compares the speed now with the average speed 0.1 to 0.2 s ago. A sudden drop is a shot. */
    private void findShots(double now, double tps, boolean feeding) {
        if (recovering != null && dipping == null && Math.abs(TARGET_TPS - tps) <= TOLERANCE_TPS) {
            recovering.recovery = now - recovering.time;
            recovering = null;
            saveShots();
        }

        if (dipping != null) {
            dipping.lowest = Math.min(dipping.lowest, tps);
            if (tps > dipping.lowest + SHOT_END_RISE_TPS) {   // speeding up again: ready for the next ball
                dipping = null;
                recent.clear();
            }
            return;
        }

        recent.addLast(new double[]{now, tps});
        while (now - recent.peekFirst()[0] > 0.2) recent.removeFirst();
        double sum = 0;
        int count = 0;
        for (double[] r : recent) {
            if (now - r[0] >= 0.1) {
                sum += r[1];
                count++;
            }
        }
        if (count == 0) return;
        double before = sum / count;

        if (before - tps >= SHOT_DROP_TPS) {
            Shot s = new Shot();
            s.number = shots.size() + 1;
            s.ball = ball++;
            s.spot = spot;
            s.feeding = feeding;
            s.time = now;
            s.before = before;
            s.lowest = tps;
            s.battery = volts;
            shots.add(s);
            dipping = s;
            recovering = s;
            saveShots();
        }
    }

    private Shot oldestUnmarked() {
        for (Shot s : shots) if (s.result.equals("unmarked")) return s;
        return null;
    }

    private void mark(String result) {
        Shot s = oldestUnmarked();
        if (s == null) return;
        s.result = result;
        if (result.equals("not_a_shot")) {   // give the ball number back
            for (Shot other : shots) {
                if (other.number > s.number) {
                    if (other.ball <= s.ball) return;   // a new load started after it
                    other.ball--;
                }
            }
            if (ball > s.ball) ball--;
        }
        saveShots();
    }

    /** Rewrites the whole (small) file each time, so nothing is lost if the robot is switched off. */
    private void saveShots() {
        if (shotsFile == null) return;
        try (BufferedWriter out = new BufferedWriter(new FileWriter(shotsFile))) {
            out.write("shot,time_s,spot,ball_in_load,result,target_tps,speed_before_tps,error_before_tps,"
                    + "at_speed,lowest_tps,drop_tps,recovery_s,battery_v,feeding,P,F\n");
            for (Shot s : shots) {
                double error = TARGET_TPS - s.before;
                out.write(String.format(Locale.US, "%d,%.2f,%s,%d,%s,%.0f,%.0f,%.0f,%s,%.0f,%.0f,%s,%.2f,%d,%.3f,%.3f\n",
                        s.number, s.time, s.spot, s.ball, s.result, TARGET_TPS, s.before, error,
                        Math.abs(error) <= TOLERANCE_TPS ? "yes" : "no", s.lowest, s.before - s.lowest,
                        Double.isNaN(s.recovery) ? "" : String.format(Locale.US, "%.2f", s.recovery),
                        s.battery, s.feeding ? 1 : 0, P, F));
            }
        } catch (IOException e) {
            fileError = e.getMessage();
        }
    }

    private void showScreen(double tps) {
        int[] hits = new int[2], marked = new int[2];   // [0] = at speed, [1] = off speed
        for (Shot s : shots) {
            boolean hit = s.result.equals("hit");
            if (!hit && !s.result.equals("miss")) continue;
            int i = Math.abs(TARGET_TPS - s.before) <= TOLERANCE_TPS ? 0 : 1;
            marked[i]++;
            if (hit) hits[i]++;
        }
        Shot next = oldestUnmarked();

        if (fileError != null) telemetry.addData("LOG FILE ERROR", fileError);
        telemetry.addData("Speed", "%.0f / %.0f  %s", tps, TARGET_TPS,
                Math.abs(TARGET_TPS - tps) <= TOLERANCE_TPS ? "AT SPEED" : "");
        if (samples > 0) {
            telemetry.addData("Time at speed", "%.0f%%  (average error %.0f)",
                    100.0 * samplesAtSpeed / samples, errorSum / samples);
        }
        telemetry.addData("Spot (Y)", spot);
        telemetry.addData("Next ball (RB = new load)", ball);
        telemetry.addData("Mark now", next == null ? "nothing waiting"
                : "shot " + next.number + ":  UP = hit, DOWN = miss, LEFT = not a shot");
        telemetry.addData("Hits when at speed", "%d of %d", hits[0], marked[0]);
        telemetry.addData("Hits when off speed", "%d of %d", hits[1], marked[1]);
        telemetry.update();
    }
}
