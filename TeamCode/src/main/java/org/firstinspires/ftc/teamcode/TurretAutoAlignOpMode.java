package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Driver test OpMode for an AprilTag-tracking positional-servo turret.
 *
 * <p>This OpMode assumes the webcam is rigidly mounted to the turret, so rotating the turret
 * changes {@link AprilTagDetection#ftcPose} bearing. With a chassis-mounted camera, use an
 * absolute turret-angle calculation instead; repeatedly applying the camera bearing would run
 * the turret into a software limit.
 *
 * <p>Controls: A toggles auto-align, right stick X manually moves the turret while held, and X
 * commands the safe home position. With auto-align enabled, losing the target holds the last
 * command rather than searching blindly.
 */
@Config
@TeleOp(name = "AprilTag Turret Auto Align", group = "Vision")
public final class TurretAutoAlignOpMode extends LinearOpMode {
    /** Driver Station configuration name of the camera attached to the turret. */
    public static String WEBCAM_NAME = "Webcam 1";

    /**
     * Track this individual tag ID, or leave at -1 to track the closest valid pose.
     *
     * <p>SDK 12 reports some game objects as cluster detections; exact-ID selection applies only
     * to individual tag detections. The default closest-target mode supports either kind.
     */
    public static int DESIRED_TAG_ID = -1;

    public static int CAMERA_WIDTH = 640;
    public static int CAMERA_HEIGHT = 480;
    public static float APRIL_TAG_DECIMATION = 1.0f;
    public static boolean SHOW_CAMERA_PREVIEW = false;
    public static double MANUAL_STICK_DEADBAND = 0.05;

    @Override
    public void runOpMode() {
        if (hardwareMap.tryGet(Servo.class, TurretMechanism.SERVO_NAME) == null) {
            telemetry.addLine("Turret servo not found: '" + TurretMechanism.SERVO_NAME + "'");
            telemetry.addLine("Add a positional servo with that exact name in the RC configuration.");
            telemetry.update();
            waitForStart();
            return;
        }

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, WEBCAM_NAME);
        if (webcam == null) {
            telemetry.addLine("Webcam not found: '" + WEBCAM_NAME + "'");
            telemetry.addLine("Add it to the RC configuration, then match WEBCAM_NAME.");
            telemetry.update();
            waitForStart();
            return;
        }

        TurretMechanism turret = new TurretMechanism(hardwareMap);
        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        aprilTag.setDecimation(APRIL_TAG_DECIMATION);

        VisionPortal portal = null;
        try {
            portal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(SHOW_CAMERA_PREVIEW)
                    .addProcessor(aprilTag)
                    .build();

            telemetry.addLine("Ready: A toggles auto-align; right stick X is manual; X homes.");
            telemetry.addLine("Verify the camera is mounted on the turret before enabling auto-align.");
            telemetry.update();

            waitForStart();

            boolean autoAlignEnabled = false;
            boolean previousA = false;
            boolean previousX = false;

            while (opModeIsActive()) {
                if (gamepad1.a && !previousA) {
                    autoAlignEnabled = !autoAlignEnabled;
                }
                previousA = gamepad1.a;

                if (gamepad1.x && !previousX) {
                    turret.home();
                }
                previousX = gamepad1.x;
                previousX = gamepad1.x;

                List<AprilTagDetection> detections = aprilTag.getDetections();
                AprilTagDetection target = selectTarget(detections);

                double manualInput = gamepad1.right_stick_x;
                boolean manualOverride = Math.abs(manualInput) > MANUAL_STICK_DEADBAND;
                if (manualOverride) {
                    turret.manualControl(manualInput);
                } else if (autoAlignEnabled && target != null) {
                    turret.trackBearing(target.ftcPose.bearing);
                } else if (autoAlignEnabled && target != null) {
                    turret.trackBearing(target.ftcPose.bearing);
                } else {
                    turret.hold();
                }

                addTelemetry(portal, turret, target, autoAlignEnabled, manualOverride, detections);
                telemetry.update();
            }
        } finally {
            if (portal != null) {
                portal.close();
            }
        }
    }

    private static AprilTagDetection selectTarget(List<AprilTagDetection> detections) {
        if (detections == null) {
            return null;
        }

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

            if (detection.ftcPose.range < closestRange) {
                closest = detection;
                closestRange = detection.ftcPose.range;
            }
        }
        return closest;
    }

    private void addTelemetry(
            VisionPortal portal,
            TurretMechanism turret,
            AprilTagDetection target,
            boolean autoAlignEnabled,
            boolean manualOverride,
            List<AprilTagDetection> detections
    ) {
        telemetry.addData("camera", portal.getCameraState());
        telemetry.addData("fps", "%.1f", portal.getFps());
        telemetry.addData("detections", detections == null ? 0 : detections.size());
        telemetry.addData("auto align", autoAlignEnabled ? "ON" : "OFF");
        telemetry.addData("turret command", "%.3f%s", turret.getCommandedPosition(),
                turret.isAtSoftLimit() ? " (soft limit)" : "");

        if (manualOverride) {
            telemetry.addLine("Manual override: release right stick X to resume auto-align.");
        } else if (target == null) {
            telemetry.addLine(autoAlignEnabled
                    ? "No valid target: holding last turret command."
                    : "A toggles auto-align; right stick X moves the turret.");
        } else {
            telemetry.addData("target", describeTarget(target));
            telemetry.addData("bearing", "%.1f deg", target.ftcPose.bearing);
            telemetry.addData("range", "%.1f in", target.ftcPose.range);
        }
    }

    private static String describeTarget(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            return "tag " + ((AprilTagSingleDetection) detection).id;
        }
        return "closest cluster/tag";
    }
}
