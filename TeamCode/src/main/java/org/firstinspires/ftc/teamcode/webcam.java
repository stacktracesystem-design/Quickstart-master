// package org.firstinspires.ftc.teamcode;

// import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
// import com.qualcomm.robotcore.hardware.DcMotor;
// import com.qualcomm.robotcore.hardware.DcMotorSimple;

// import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
// import org.firstinspires.ftc.vision.VisionPortal;
// import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
// import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
// import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
// import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
// import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;

// @TeleOp(name = "webcam", group = "Test")
// public class webcam extends LinearOpMode {

//     // Motors
//     private DcMotor leftfront;
//     private DcMotor rightfront;
//     private DcMotor leftback;
//     private DcMotor rightback;

//     // Webcam and AprilTag
//     private AprilTagProcessor aprilTag;
//     private VisionPortal visionPortal;

//     // Desired distance in inches
//     private static final double TARGET_DISTANCE = 12.0;

//     // Proportional control gains
//     private static final double DRIVE_GAIN = 0.025;
//     private static final double STRAFE_GAIN = 0.020;
//     private static final double TURN_GAIN = 0.010;

//     // Maximum automatic movement powers
//     private static final double MAX_DRIVE = 0.25;
//     private static final double MAX_STRAFE = 0.20;
//     private static final double MAX_TURN = 0.15;

//     // Alignment tolerances
//     private static final double RANGE_TOLERANCE = 2.0;
//     private static final double X_TOLERANCE = 1.5;
//     private static final double BEARING_TOLERANCE = 3.0;

//     @Override
//     public void runOpMode() {

//         // Initialize motors
//         leftfront = hardwareMap.get(
//                 DcMotor.class, "leftfront");

//         rightfront = hardwareMap.get(
//                 DcMotor.class, "rightfront");

//         leftback = hardwareMap.get(
//                 DcMotor.class, "leftback");

//         rightback = hardwareMap.get(
//                 DcMotor.class, "rightback");

//         // Motor directions
//         leftfront.setDirection(
//                 DcMotorSimple.Direction.REVERSE);

//         leftback.setDirection(
//                 DcMotorSimple.Direction.REVERSE);

//         rightfront.setDirection(
//                 DcMotorSimple.Direction.FORWARD);

//         rightback.setDirection(
//                 DcMotorSimple.Direction.FORWARD);

//         // Brake when motor power is zero
//         leftfront.setZeroPowerBehavior(
//                 DcMotor.ZeroPowerBehavior.BRAKE);

//         rightfront.setZeroPowerBehavior(
//                 DcMotor.ZeroPowerBehavior.BRAKE);

//         leftback.setZeroPowerBehavior(
//                 DcMotor.ZeroPowerBehavior.BRAKE);

//         rightback.setZeroPowerBehavior(
//                 DcMotor.ZeroPowerBehavior.BRAKE);

//         // Initialize BIOBUZZ AprilTag library
//         aprilTag = new AprilTagProcessor.Builder()
//                 .setTagLibrary(
//                         AprilTagGameDatabase
//                                 .getCurrentGameTagLibrary())
//                 .build();

//         // Initialize Logitech C270 webcam
//         visionPortal = new VisionPortal.Builder()
//                 .setCamera(
//                         hardwareMap.get(
//                                 WebcamName.class,
//                                 "Webcam 1"))
//                 .addProcessor(aprilTag)
//                 .build();

//         telemetry.addLine("Webcam initialized");
//         telemetry.addLine("BIOBUZZ library loaded");
//         telemetry.addLine("Joysticks: Manual driving");
//         telemetry.addLine("Hold A: Automatic alignment");
//         telemetry.addLine("Release A: Manual driving");
//         telemetry.addLine("Press START to begin");
//         telemetry.update();

//         waitForStart();

//         try {

//             while (opModeIsActive()) {

//                 AprilTagDetection target = null;

//                 // Find closest visible AprilTag
//                 for (AprilTagDetection detection :
//                         aprilTag.getDetections()) {

//                     if (detection.ftcPose != null) {

//                         if (target == null ||
//                                 detection.ftcPose.range
//                                 < target.ftcPose.range) {

//                             target = detection;
//                         }
//                     }
//                 }

//                 // Default movement commands
//                 double drive = 0.0;
//                 double strafe = 0.0;
//                 double turn = 0.0;

//                 // NEW: Manual driving when A is not held
//                 if (!gamepad1.a) {

//                     drive = -gamepad1.left_stick_y;
//                     strafe = gamepad1.left_stick_x;
//                     turn = gamepad1.right_stick_x;

//                  //   telemetry.addLine(" ");

//                 }

//                 // NEW: Automatic alignment when A is held
//                 else if (target != null) {

//                     telemetry.addLine("AUTO ALIGNMENT");

//                     // Calculate tracking errors
//                     double rangeError =
//                             target.ftcPose.range
//                             - TARGET_DISTANCE;

//                     double bearingError =
//                             target.ftcPose.bearing;

//                     double xError =
//                             target.ftcPose.x;

//                     // Forward / backward correction
//                     if (Math.abs(rangeError)
//                             > RANGE_TOLERANCE) {

//                         drive = clip(
//                                 rangeError * DRIVE_GAIN,
//                                 MAX_DRIVE);
//                     }

//                     // Sideways correction
//                     if (Math.abs(xError)
//                             > X_TOLERANCE) {

//                         strafe = clip(
//                                 xError * STRAFE_GAIN,
//                                 MAX_STRAFE);
//                     }

//                     // Turn toward AprilTag using bearing
//                     if (Math.abs(bearingError)
//                             > BEARING_TOLERANCE) {

//                         turn = clip(
//                                 bearingError * TURN_GAIN,
//                                 MAX_TURN);
//                     }

//                     // Check if robot is aligned
//                     boolean aligned =
//                             Math.abs(rangeError)
//                                     <= RANGE_TOLERANCE
//                             &&
//                             Math.abs(xError)
//                                     <= X_TOLERANCE
//                             &&
//                             Math.abs(bearingError)
//                                     <= BEARING_TOLERANCE;

//                     if (aligned) {

//                         drive = 0;
//                         strafe = 0;
//                         turn = 0;

//                         telemetry.addLine("ALIGNED!");

//                     } else {

//                         telemetry.addLine(
//                                 "Tracking and aligning...");
//                     }

//                     // Display individual AprilTag ID
//                     if (target instanceof AprilTagSingleDetection) {

//                         AprilTagSingleDetection single =
//                                 (AprilTagSingleDetection) target;

//                         telemetry.addData(
//                                 "AprilTag ID", single.id);

//                     }

//                     // Display BIOBUZZ cluster name
//                     else if (target instanceof AprilTagClusterDetection) {

//                         AprilTagClusterDetection cluster =
//                                 (AprilTagClusterDetection) target;

//                         telemetry.addData(
//                                 "BIOBUZZ Cluster",
//                                 cluster.metadata != null
//                                         ? cluster.metadata.name
//                                         : "Detected");

//                     } else {

//                         telemetry.addData(
//                                 "AprilTag ID", "Unavailable");
//                     }

//                     // AprilTag telemetry
//                     telemetry.addData(
//                             "Distance (in)",
//                             target.ftcPose.range);

//                     telemetry.addData(
//                             "Range Error",
//                             rangeError);

//                     telemetry.addData(
//                             "Bearing (deg)",
//                             target.ftcPose.bearing);

//                     telemetry.addData(
//                             "Bearing Error",
//                             bearingError);

//                     telemetry.addData(
//                             "X Offset (in)",
//                             xError);

//                     telemetry.addData(
//                             "Aligned",
//                             aligned);

//                 }

//                 // A is held but no AprilTag is detected
//                 else {

//                     drive = 0;
//                     strafe = 0;
//                     turn = 0;

//                     telemetry.addLine("AUTO ALIGNMENT");
//                     telemetry.addLine("No AprilTag detected");
//                     telemetry.addLine("Robot stopped");
//                     telemetry.addData("Aligned", false);
//                 }

//                 // Mecanum drive calculations
//                 double fl = drive + strafe + turn;
//                 double fr = drive - strafe - turn;
//                 double bl = drive - strafe + turn;
//                 double br = drive + strafe - turn;

//                 // Normalize motor powers
//                 double max = Math.max(
//                         1.0,
//                         Math.max(
//                                 Math.max(
//                                         Math.abs(fl),
//                                         Math.abs(fr)),
//                                 Math.max(
//                                         Math.abs(bl),
//                                         Math.abs(br))
//                         )
//                 );

//                 // Apply motor powers
//                 leftfront.setPower(fl / max);
//                 rightfront.setPower(fr / max);
//                 leftback.setPower(bl / max);
//                 rightback.setPower(br / max);

//                 // Movement telemetry
//                 telemetry.addData("A Button", gamepad1.a);
//                 telemetry.addData("Drive", drive);
//                 telemetry.addData("Strafe", strafe);
//                 telemetry.addData("Turn", turn);

//                 telemetry.update();

//                 // Wait 20 milliseconds
//                 sleep(20);
//             }

//         } finally {

//             // Stop all motors
//             stopMotors();

//             // Release webcam
//             if (visionPortal != null) {
//                 visionPortal.close();
//             }
//         }
//     }

//     // Limit motor command
//     private double clip(double value, double limit) {

//         return Math.max(
//                 -limit,
//                 Math.min(limit, value));
//     }

//     // Stop drivetrain
//     private void stopMotors() {

//         leftfront.setPower(0);
//         rightfront.setPower(0);
//         leftback.setPower(0);
//         rightback.setPower(0);
//     }
// }

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;

@TeleOp(name = "webcam", group = "Test")
public class webcam extends LinearOpMode {

    // Motors
    private DcMotor leftfront;
    private DcMotor rightfront;
    private DcMotor leftback;
    private DcMotor rightback;

    // Webcam and AprilTag
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Desired distance in inches
    private static final double TARGET_DISTANCE = 12.0;

    // Proportional control gains (kP)
    private static final double DRIVE_GAIN = 0.025;
    private static final double STRAFE_GAIN = 0.020;
    private static final double TURN_GAIN = 0.010;

    // Automatic movement power limits
    private static final double MIN_DRIVE = 0.15;
    private static final double MAX_DRIVE = 0.25;
    private static final double MAX_STRAFE = 0.20;
    private static final double MAX_TURN = 0.15;

    // Alignment tolerances
    private static final double RANGE_TOLERANCE = 2.0;
    private static final double X_TOLERANCE = 1.5;
    private static final double BEARING_TOLERANCE = 3.0;

    @Override
    public void runOpMode() {

        // Initialize motors
        leftfront = hardwareMap.get(
                DcMotor.class, "leftfront");

        rightfront = hardwareMap.get(
                DcMotor.class, "rightfront");

        leftback = hardwareMap.get(
                DcMotor.class, "leftback");

        rightback = hardwareMap.get(
                DcMotor.class, "rightback");

        // Motor directions
        leftfront.setDirection(
                DcMotorSimple.Direction.REVERSE);

        leftback.setDirection(
                DcMotorSimple.Direction.REVERSE);

        rightfront.setDirection(
                DcMotorSimple.Direction.FORWARD);

        rightback.setDirection(
                DcMotorSimple.Direction.FORWARD);

        // Brake when motor power is zero
        leftfront.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        rightfront.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        leftback.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        rightback.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize BIOBUZZ AprilTag library
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(
                        AprilTagGameDatabase
                                .getCurrentGameTagLibrary())
                .build();

        // Initialize Logitech C270 webcam
        visionPortal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(
                                WebcamName.class,
                                "Webcam 1"))
                .addProcessor(aprilTag)
                .build();


        telemetry.addLine("Hold A: Automatic alignment");
        telemetry.addLine("Release A: Manual driving");
        telemetry.addLine("Press START to begin");
        telemetry.update();

        waitForStart();

        try {

            while (opModeIsActive()) {

                AprilTagDetection target = null;

                // Find closest visible AprilTag
                for (AprilTagDetection detection :
                        aprilTag.getDetections()) {

                    if (detection.ftcPose != null) {

                        if (target == null ||
                                detection.ftcPose.range
                                        < target.ftcPose.range) {

                            target = detection;
                        }
                    }
                }

                // Default movement commands
                double drive = 0.0;
                double strafe = 0.0;
                double turn = 0.0;

                // Manual driving when A is not held
                if (!gamepad1.a) {

                    drive = -gamepad1.left_stick_y;
                    strafe = gamepad1.left_stick_x;
                    turn = gamepad1.right_stick_x;

                }

                // Automatic alignment when A is held
                else if (target != null) {

                    telemetry.addLine("AUTO ALIGNMENT");

                    // Calculate tracking errors
                    double rangeError =
                            target.ftcPose.range
                                    - TARGET_DISTANCE;

                    double bearingError =
                            target.ftcPose.bearing;

                    double xError =
                            target.ftcPose.x;

                    // Forward / backward correction
                    // NEW: Minimum and maximum drive power
                    if (Math.abs(rangeError)
                            > RANGE_TOLERANCE) {

                        drive = Math.signum(rangeError) *
                                Math.max(MIN_DRIVE,
                                        Math.min(MAX_DRIVE,
                                                Math.abs(
                                                        rangeError * DRIVE_GAIN)));
                    }

                    // Sideways correction
                    if (Math.abs(xError)
                            > X_TOLERANCE) {

                        strafe = clip(
                                xError * STRAFE_GAIN,
                                MAX_STRAFE);
                    }

                    // Turn toward AprilTag using bearing
                    if (Math.abs(bearingError)
                            > BEARING_TOLERANCE) {

                        turn = clip(
                                bearingError * TURN_GAIN,
                                MAX_TURN);
                    }

                    // Check if robot is aligned
                    boolean aligned =
                            Math.abs(rangeError)
                                    <= RANGE_TOLERANCE
                                    &&
                                    Math.abs(xError)
                                            <= X_TOLERANCE
                                    &&
                                    Math.abs(bearingError)
                                            <= BEARING_TOLERANCE;

                    if (aligned) {

                        drive = 0;
                        strafe = 0;
                        turn = 0;

                        telemetry.addLine("ALIGNED!");

                    } else {

                        telemetry.addLine(
                                "Tracking and aligning...");
                    }

                    // Display individual AprilTag ID
                    if (target instanceof AprilTagSingleDetection) {

                        AprilTagSingleDetection single =
                                (AprilTagSingleDetection) target;

                        telemetry.addData(
                                "AprilTag ID", single.id);

                    }

                    // Display BIOBUZZ cluster name
                    else if (target instanceof AprilTagClusterDetection) {

                        AprilTagClusterDetection cluster =
                                (AprilTagClusterDetection) target;

                        telemetry.addData(
                                "BIOBUZZ Cluster",
                                cluster.metadata != null
                                        ? cluster.metadata.name
                                        : "Detected");

                    } else {

                        telemetry.addData(
                                "AprilTag ID", "Unavailable");
                    }

                    // AprilTag telemetry
                    telemetry.addData(
                            "Distance",
                            target.ftcPose.range);

                    telemetry.addData(
                            "Range Error",
                            rangeError);

                    telemetry.addData(
                            "Bearing",
                            target.ftcPose.bearing);

                    telemetry.addData(
                            "Bearing Error",
                            bearingError);

                    telemetry.addData(
                            "X Offset",
                            xError);

                    telemetry.addData(
                            "Aligned",
                            aligned);

                }

                // A is held but no AprilTag is detected
                else {

                    drive = 0;
                    strafe = 0;
                    turn = 0;

                    telemetry.addLine("AUTO ALIGNMENT");
                    telemetry.addLine("No AprilTag detected");
                    telemetry.addLine("Robot stopped");
                    telemetry.addData("Aligned", false);
                }

                // Mecanum drive calculations
                double fl = drive + strafe + turn;
                double fr = drive - strafe - turn;
                double bl = drive - strafe + turn;
                double br = drive + strafe - turn;

                // Normalize motor powers
                double max = Math.max(
                        1.0,
                        Math.max(
                                Math.max(
                                        Math.abs(fl),
                                        Math.abs(fr)),
                                Math.max(
                                        Math.abs(bl),
                                        Math.abs(br))
                        )
                );

                // Apply motor powers
                leftfront.setPower(fl / max);
                rightfront.setPower(fr / max);
                leftback.setPower(bl / max);
                rightback.setPower(br / max);

                // Movement telemetry
                telemetry.addData("A Button", gamepad1.a);
                telemetry.addData("Drive", drive);
                telemetry.addData("Strafe", strafe);
                telemetry.addData("Turn", turn);

                telemetry.update();

                // Wait 20 milliseconds
                sleep(20);
            }

        } finally {

            // Stop all motors
            stopMotors();

            // Release webcam
            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }

    // Limit motor command
    private double clip(double value, double limit) {

        return Math.max(
                -limit,
                Math.min(limit, value));
    }

    // Stop drivetrain
    private void stopMotors() {

        leftfront.setPower(0);
        rightfront.setPower(0);
        leftback.setPower(0);
        rightback.setPower(0);
    }
}

  