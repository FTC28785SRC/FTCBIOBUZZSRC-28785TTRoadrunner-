package org.firstinspires.ftc.teamcode.turret;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.hive.AprilTagDashboardOpMode;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

@TeleOp(name = "Turret Auto Align OpMode Tutorial", group = "Vision")
public class TurretAutoAlignOpMode extends OpMode {
    // BIOBUZZ Competition Manual §9.9, Figure 9-17: red 30–37, blue 38–45.
    private static final int FIRST_FIELD_TAG = 30;
    private static final int LAST_FIELD_TAG = 45;
    private static final int PRACTICE_TAG = 20;
    private static final double[] STEP_SIZES = {0.0001, 0.001, 0.01, 0.1};

    private final TurretMechanism turretMechanism = new TurretMechanism();
    private AprilTagProcessor aprilTag;
    public VisionPortal portal;
    private int trackedId = -1;
    private int stepIndex;
    private boolean bWasPressed;

    public double fx = 964.925563109;
    public double fy = 964.925563109;
    public double cx = 635.030859523;
    public double cy = 343.251390137;
    public double k1 = 0.0564851016451;
    public double k2 = -0.208839941003;
    public double p1 = 0.00201191469656;
    public double p2 = -0.00478266525436;
    public double k3 = 0.165947376877;
    public double skew = 0.0;

    @Override
    public void init() {
        turretMechanism.init(hardwareMap);
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(buildTagLibrary())
                .setLensIntrinsics(fx, fy, cx, cy)
                .build();
        aprilTag.setDecimation(4f);
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .build();
        telemetry.addLine("After START the turret automatically aligns to a visible target tag.");
        telemetry.update();
    }

    @Override
    public void start() {
        turretMechanism.resetTimer();
    }

    @Override
    public void loop() {
        AprilTagSingleDetection target = null;
        AprilTagSingleDetection practice = null;
        int totalDetections = 0;
        String status = "No target tag in view";
        if (portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
            for (AprilTagDetection detection : aprilTag.getDetections()) {
                totalDetections++;
                if (!(detection instanceof AprilTagSingleDetection)) {
                    continue;
                }
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                if (tag.id != PRACTICE_TAG && (tag.id < FIRST_FIELD_TAG || tag.id > LAST_FIELD_TAG)) {
                    continue;
                }
                if (tag.ftcPose == null || !Double.isFinite(tag.ftcPose.bearing)) {
                    status = "Target tag has no usable bearing";
                    continue;
                }
                if (tag.id == PRACTICE_TAG) {
                    practice = tag;
                } else if (tag.id == trackedId) {
                    target = tag;
                    break;
                } else if (target == null || Math.abs(tag.ftcPose.bearing) < Math.abs(target.ftcPose.bearing)) {
                    target = tag;
                }
            }
            if (target == null) {
                target = practice;
            }
            if (target == null && totalDetections > 0 && "No target tag in view".equals(status)) {
                status = "No target tag in view (" + totalDetections + " other detections)";
            }
        } else {
            status = "Camera is not streaming";
        }
        trackedId = target == null ? -1 : target.id;
        turretMechanism.update(target);

        if (gamepad1.b && !bWasPressed) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }
        bWasPressed = gamepad1.b;

        double step = STEP_SIZES[stepIndex];
        if (gamepad1.dpadRightWasPressed()) {
            turretMechanism.setKP(turretMechanism.getKP() + step);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            turretMechanism.setKP(turretMechanism.getKP() - step);
        }
        if (gamepad1.dpadUpWasPressed()) {
            turretMechanism.setKD(turretMechanism.getKD() + step);
        }
        if (gamepad1.dpadDownWasPressed()) {
            turretMechanism.setKD(turretMechanism.getKD() - step);
        }

        if (target == null) {
            telemetry.addData("Turret stopped", status);
        } else {
            telemetry.addData("Target tag ID", target.id);
            telemetry.addData("Bearing (deg)", "%.2f", target.ftcPose.bearing);
            telemetry.addData("Frame age (ms)", (System.nanoTime() - target.frameAcquisitionNanoTime) / 1_000_000L);
            if (turretMechanism.getAppliedPower() == 0.0 && !turretMechanism.getStopReason().isEmpty()) {
                telemetry.addData("Turret stopped", turretMechanism.getStopReason());
            }
        }
        if (turretMechanism.hasOverCurrentFault()) {
            telemetry.addLine("Turret overcurrent - motor disabled for this OpMode");
        }
        telemetry.addData("Motor power", "%.3f", turretMechanism.getAppliedPower());
        telemetry.addData("kP", "%.5f", turretMechanism.getKP());
        telemetry.addData("kD", "%.5f", turretMechanism.getKD());
        telemetry.addData("Step Size", step);
        telemetry.addData("FPS", "%.1f", portal.getFps());
    }

    private static AprilTagLibrary buildTagLibrary() {
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder()
                .setAllowOverwrite(true)
                .addLibrary(AprilTagDashboardOpMode.perTagLibrary());
        // Tag 20 is in the DECODE library rather than the current BioBuzz game library.
        AprilTagMetadata practiceTag = AprilTagGameDatabase.getDecodeTagLibrary().lookupTag(PRACTICE_TAG);
        if (practiceTag != null) {
            builder.addTag(practiceTag);
        }
        return builder.build();
    }

    @Override
    public void stop() {
        try {
            turretMechanism.stop();
        } finally {
            if (portal != null) {
                portal.close();
                portal = null;
            }
        }
    }
}
