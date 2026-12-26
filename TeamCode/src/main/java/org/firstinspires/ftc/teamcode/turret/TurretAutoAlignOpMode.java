package org.firstinspires.ftc.teamcode.turret;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.hive.AprilTagConfig;
import org.firstinspires.ftc.teamcode.hive.UpsideDownFlipProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Set;

/**
 * Driver TeleOp for a low-speed, encoder-limited (±270 deg) AprilTag tracking turret with a
 * turret-mounted USB webcam.
 *
 * <p>Controls:
 * <ul>
 *   <li><b>Y</b>: Calibrate physical forward as 0 deg (once per run; motion stays locked until
 *       calibrated). Pressing Y again later cancels auto-align and holds current heading.</li>
 *   <li><b>A</b>: Toggle AprilTag auto-align ON/OFF.</li>
 *   <li><b>X</b>: Cancel auto-align and unwind back to 0 deg (home).</li>
 *   <li><b>Right Stick X</b>: Low-speed manual override (cancels auto-align while held and holds
 *       position when released).</li>
 * </ul>
 *
 * <p>Requires the webcam to be rigidly mounted on the turret so rotating the turret reduces
 * {@code ftcPose.bearing} toward zero. Uses MJPEG at 640x480 to match OV9281/Arducam cameras.
 */
@Config
@TeleOp(name = "AprilTag Turret Auto Align", group = "Vision")
public final class TurretAutoAlignOpMode extends LinearOpMode {
    /** Driver Station configuration name of the webcam mounted on the turret. */
    public static String WEBCAM_NAME = "Webcam 1";

    /** Set true if the webcam is mounted upside down (rotates frames 180 deg before detection). */
    public static boolean FLIP_UPSIDE_DOWN = false;

    /** Nonnegative ID selects that single AprilTag; -1 selects the closest valid tag or cluster. */
    public static int DESIRED_TAG_ID = -1;

    public static int CAMERA_WIDTH = 640;
    public static int CAMERA_HEIGHT = 480;
    public static float APRIL_TAG_DECIMATION = 1.0f;
    public static boolean SHOW_CAMERA_PREVIEW = false;
    public static double MANUAL_STICK_DEADBAND = 0.05;

    @Override
    public void runOpMode() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, TurretMechanism.MOTOR_NAME);
        if (motor == null) {
            telemetry.addData("Missing turret motor", TurretMechanism.MOTOR_NAME);
            telemetry.addLine("Add an encoder-equipped motor with that exact name in RC config.");
            telemetry.update();
            waitForStart();
            return;
        }

        TurretMechanism turret = new TurretMechanism(motor);
        VisionPortal portal = null;
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, WEBCAM_NAME);
            if (webcam == null) {
                telemetry.addData("Missing turret webcam", WEBCAM_NAME);
                List<WebcamName> available = hardwareMap.getAll(WebcamName.class);
                if (!available.isEmpty()) {
                    StringBuilder names = new StringBuilder();
                    for (WebcamName w : available) {
                        Set<String> cfgNames = hardwareMap.getNamesOf(w);
                        if (!cfgNames.isEmpty()) {
                            if (names.length() > 0) {
                                names.append(", ");
                            }
                            names.append(cfgNames.iterator().next());
                        }
                    }
                    if (names.length() > 0) {
                        telemetry.addData("Configured webcams", names.toString());
                    }
                }
                telemetry.addLine("Update WEBCAM_NAME or check the RC configuration.");
                telemetry.update();
                waitForStart();
                return;
            }

            AprilTagConfig flipConfig = new AprilTagConfig();
            flipConfig.flipUpsideDown = FLIP_UPSIDE_DOWN;

            AprilTagProcessor aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(false)
                    .setDrawCubeProjection(false)
                    .setDrawTagOutline(true)
                    .setDrawTagID(true)
                    .build();
            aprilTag.setDecimation(APRIL_TAG_DECIMATION);

            // MJPEG avoids the black-screen issue seen with YUY2 at 640x480 on OV9281 cameras.
            // Flip processor must run first so detections and preview match upright coordinates.
            portal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(SHOW_CAMERA_PREVIEW)
                    .addProcessor(new UpsideDownFlipProcessor(flipConfig))
                    .addProcessor(aprilTag)
                    .build();

            telemetry.addLine("Place the turret at physical forward (0 deg) before calibrating.");
            telemetry.addLine("After START: Y calibrates once (required to unlock motion).");
            telemetry.addLine("A toggles auto-align | X homes to 0 | Right Stick X manual.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }
            runControls(turret, portal, aprilTag, flipConfig);
        } finally {
            try {
                turret.stop();
            } finally {
                if (portal != null) {
                    portal.close();
                }
            }
        }
    }

    private void runControls(
            TurretMechanism turret,
            VisionPortal portal,
            AprilTagProcessor aprilTag,
            AprilTagConfig flipConfig
    ) {
        boolean autoAlign = false;
        boolean wasManual = false;
        boolean previousA = gamepad1.a;
        boolean previousX = gamepad1.x;
        boolean previousY = gamepad1.y;
        AprilTagDetection target = null;
        int detectionCount = 0;

        while (opModeIsActive()) {
            flipConfig.flipUpsideDown = FLIP_UPSIDE_DOWN;

            boolean a = gamepad1.a;
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;
            boolean togglePressed = a && !previousA;
            boolean homePressed = x && !previousX;
            boolean yPressed = y && !previousY;
            previousA = a;
            previousX = x;
            previousY = y;

            double stick = gamepad1.right_stick_x;
            boolean calibrated = turret.isCalibrated();
            boolean manual = calibrated && !yPressed && Math.abs(stick) > MANUAL_STICK_DEADBAND;

            if (!calibrated || yPressed || homePressed || manual) {
                autoAlign = false;
            } else if (togglePressed) {
                autoAlign = !autoAlign;
            }

            // Null means no new frame has finished since the previous loop iteration.
            List<AprilTagDetection> fresh = aprilTag.getFreshDetections();
            if (fresh != null) {
                detectionCount = fresh.size();
                target = selectTarget(fresh);
            }

            if (manual) {
                // Negate right_stick_x to match TeleOp/testIMU convention (+heading = CCW/left).
                turret.manualControl(-stick);
            } else {
                if (yPressed && !calibrated) {
                    turret.zeroHeadingAtCurrentPosition();
                } else if (yPressed) {
                    turret.captureCurrentHeading();
                } else if (homePressed) {
                    turret.home();
                } else if (wasManual || (togglePressed && !autoAlign)) {
                    turret.captureCurrentHeading();
                } else if (autoAlign && fresh != null && target != null) {
                    turret.trackBearing(target.ftcPose.bearing);
                } else {
                    turret.hold();
                }
                turret.periodic();
            }
            wasManual = manual;

            addTelemetry(portal, turret, target, detectionCount, autoAlign, manual);
            telemetry.update();
        }
    }

    private static AprilTagDetection selectTarget(List<AprilTagDetection> detections) {
        AprilTagDetection closest = null;
        double closestRange = Double.POSITIVE_INFINITY;
        for (AprilTagDetection detection : detections) {
            if (detection == null || detection.ftcPose == null) {
                continue;
            }
            if (DESIRED_TAG_ID >= 0
                    && (!(detection instanceof AprilTagSingleDetection)
                    || ((AprilTagSingleDetection) detection).id != DESIRED_TAG_ID)) {
                continue;
            }
            double range = detection.ftcPose.range;
            if (Double.isFinite(detection.ftcPose.bearing)
                    && Double.isFinite(range)
                    && range > 0.0
                    && range < closestRange) {
                closest = detection;
                closestRange = range;
            }
        }
        return closest;
    }

    private void addTelemetry(
            VisionPortal portal,
            TurretMechanism turret,
            AprilTagDetection target,
            int detectionCount,
            boolean autoAlign,
            boolean manual
    ) {
        telemetry.addData("camera", portal.getCameraState());
        telemetry.addData("fps", "%.1f", portal.getFps());
        telemetry.addData("detections (last frame)", detectionCount);
        telemetry.addData("auto align", autoAlign ? "ON" : "OFF");
        telemetry.addData("travel limits", "%.0f to %+.0f deg",
                TurretMechanism.MIN_HEADING_DEGREES, TurretMechanism.MAX_HEADING_DEGREES);
        telemetry.addData("motor power", "%.2f%s",
                turret.getCommandedPower(),
                turret.isCalibrated() && turret.isAtTarget() ? " (at target)" : "");

        if (!turret.isCalibrated()) {
            telemetry.addLine("LOCKED: Place turret at forward (0 deg) and press Y to calibrate.");
            if (!Double.isFinite(TurretMechanism.TICKS_PER_TURRET_REVOLUTION)
                    || TurretMechanism.TICKS_PER_TURRET_REVOLUTION <= 0.0) {
                telemetry.addLine("ERROR: TICKS_PER_TURRET_REVOLUTION must be positive and finite.");
            }
            return;
        }

        double heading = turret.getCurrentHeadingDegrees();
        telemetry.addData("current heading", "%+.1f deg", heading);
        telemetry.addData("target heading", "%+.1f deg", turret.getTargetHeadingDegrees());
        telemetry.addData("heading error", "%+.1f deg", turret.getHeadingErrorDegrees());
        if (heading >= TurretMechanism.MAX_HEADING_DEGREES) {
            telemetry.addLine("AT UPPER LIMIT (+270 deg). Only negative motion allowed.");
        } else if (heading <= TurretMechanism.MIN_HEADING_DEGREES) {
            telemetry.addLine("AT LOWER LIMIT (-270 deg). Only positive motion allowed.");
        }

        if (manual) {
            telemetry.addLine("Manual override active (auto-align OFF).");
        } else if (autoAlign && target == null) {
            telemetry.addLine("No valid target. Holding last requested heading.");
        }
        if (target != null) {
            telemetry.addData("target (last frame)", describeTarget(target));
            telemetry.addData("bearing", "%+.1f deg", target.ftcPose.bearing);
            telemetry.addData("range", "%.1f in", target.ftcPose.range);
        }
    }

    private static String describeTarget(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            return "tag " + ((AprilTagSingleDetection) detection).id;
        }
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            return cluster.metadata != null ? "cluster " + cluster.metadata.name : "cluster";
        }
        return "target";
    }
}
