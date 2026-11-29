package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * Your new 9-path route, rewritten to run in OnBot Java with NO extra libraries.
 * Uses a goBILDA Pinpoint odometry computer (built into the FTC SDK) + mecanum drive.
 *
 * Robot configuration names needed (change below if yours differ):
 *   motors:   frontLeft, frontRight, backRight
 *   I2C:      pinpoint  (goBILDA Pinpoint Odometry Computer)
 */
@Autonomous(name = "Pedro V2", group = "Auto")
public class PedroV2 extends LinearOpMode {

    // ---------------- TUNE THESE ----------------
    static final double MAX_POWER      = 0.6;   // top speed (0..1). Start slow!
    static final double KP_DRIVE       = 0.08;  // power per inch of error
    static final double KP_TURN        = 1.2;   // power per radian of heading error
    static final double MIN_POWER      = 0.08;  // overcomes friction near the target
    static final double POS_TOLERANCE  = 1.0;   // inches
    static final double HEAD_TOLERANCE = Math.toRadians(3);
    static final double SEGMENT_TIMEOUT = 4.0;  // seconds per path, so the robot never gets stuck

    // Pinpoint pod offsets (mm) — measure on YOUR robot (see goBILDA Pinpoint docs)
    static final double X_POD_OFFSET_MM = -84.0;
    static final double Y_POD_OFFSET_MM = -168.0;
    // --------------------------------------------

    // Heading modes (same as your Pedro code)
    static final int LINEAR = 0, TANGENT = 1, REVERSE_TANGENT = 2;

    // Poses: {x inches, y inches, heading degrees}
    static final double[][] P = {
            {57.8760,  6.3920,   90},         // start
            { 7.7718, 18.4915,  180},         // point1
            { 7.7048,  7.5708,  -90.3517},    // point2
            {58.3553,  6.1638,   -1.5911},    // point3
            {14.6726, 47.3007,  136.7193},    // point4
            { 7.7718, 47.2337, -179.4437},    // point5
            {58.6233, 18.0225,  150.1252},    // point6
            {58.8243,  6.1638,   90.971},     // point7
            {17.5535, 96.4773,  114.5591},    // point8
            { 7.7048, 96.4773,    0},         // point9
    };

    // Heading mode for path1...path9
    static final int[] MODE = {
            LINEAR, TANGENT, TANGENT, TANGENT, TANGENT,
            REVERSE_TANGENT, REVERSE_TANGENT, TANGENT, REVERSE_TANGENT
    };

    DcMotor fl, fr, bl, br;
    GoBildaPinpointDriver odo;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "backLeft");
        br = hardwareMap.get(DcMotor.class, "backRight");

        // Typical mecanum setup: left side reversed. Flip if the robot drives backwards/spins.
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        sleep(300); // let the IMU finish resetting

        telemetry.addLine("Ready. Place robot at the start pose.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Tell odometry where the robot starts on the field
        odo.setPosition(new Pose2D(DistanceUnit.INCH, P[0][0], P[0][1],
                AngleUnit.DEGREES, P[0][2]));

        for (int i = 0; i < MODE.length && opModeIsActive(); i++) {
            followSegment(i + 1, P[i], P[i + 1], MODE[i]);
        }
        stopDrive();
    }

    /** Drive from pose a to pose b, controlling heading like Pedro's interpolation. */
    void followSegment(int pathNum, double[] a, double[] b, int mode) {
        double segDx = b[0] - a[0], segDy = b[1] - a[1];
        double segLen = Math.hypot(segDx, segDy);
        double tangent = Math.atan2(segDy, segDx);
        double startH = Math.toRadians(a[2]);
        double endH = Math.toRadians(b[2]);

        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < SEGMENT_TIMEOUT) {
            odo.update();
            Pose2D pos = odo.getPosition();
            double x = pos.getX(DistanceUnit.INCH);
            double y = pos.getY(DistanceUnit.INCH);
            double h = pos.getHeading(AngleUnit.RADIANS);

            double dx = b[0] - x, dy = b[1] - y;
            double dist = Math.hypot(dx, dy);

            // Target heading
            double targetH;
            if (mode == TANGENT) {
                targetH = tangent;
            } else if (mode == REVERSE_TANGENT) {
                targetH = tangent + Math.PI;
            } else { // LINEAR: blend start->end heading by progress
                double t = segLen < 1e-6 ? 1 : clamp(1 - dist / segLen, 0, 1);
                targetH = startH + angleWrap(endH - startH) * t;
            }
            double hErr = angleWrap(targetH - h);

            if (dist < POS_TOLERANCE && Math.abs(hErr) < HEAD_TOLERANCE) break;

            // Drive power in field frame, toward target
            double speed = Math.min(MAX_POWER, KP_DRIVE * dist);
            if (dist > POS_TOLERANCE) speed = Math.max(speed, MIN_POWER);
            else speed = 0;
            double fx = dist > 1e-6 ? dx / dist * speed : 0;
            double fy = dist > 1e-6 ? dy / dist * speed : 0;

            // Rotate field -> robot frame (forward / left)
            double forward = fx * Math.cos(h) + fy * Math.sin(h);
            double left    = -fx * Math.sin(h) + fy * Math.cos(h);
            double turn    = clamp(KP_TURN * hErr, -MAX_POWER, MAX_POWER);

            setDrive(forward, left, turn);

            telemetry.addData("Path", pathNum);
            telemetry.addData("x / y", "%.1f / %.1f", x, y);
            telemetry.addData("heading", "%.1f deg", Math.toDegrees(h));
            telemetry.addData("dist left", "%.1f in", dist);
            telemetry.update();
        }
        stopDrive();
    }

    /** forward = +X robot, left = +Y robot, turn = counter-clockwise positive. */
    void setDrive(double forward, double left, double turn) {
        double pfl = forward - left - turn;
        double pfr = forward + left + turn;
        double pbl = forward + left - turn;
        double pbr = forward - left + turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(pfl), Math.abs(pfr)),
                Math.max(Math.abs(pbl), Math.abs(pbr))));
        fl.setPower(pfl / max);
        fr.setPower(pfr / max);
        bl.setPower(pbl / max);
        br.setPower(pbr / max);
    }

    void stopDrive() { setDrive(0, 0, 0); }

    static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}