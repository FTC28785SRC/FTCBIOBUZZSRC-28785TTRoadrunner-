package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.apriltag.AprilTagDetection;
import org.openftc.apriltag.AprilTagDetectorJNI;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvWebcam;
import org.openftc.easyopencv.TimestampedOpenCvPipeline;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;

/**
 * C922 AprilTag turret tracking.
 * Camera transport is kept identical to C922AbcFpsTest mode A:
 * 1280x720, MJPEG, UPRIGHT, asynchronous open, no manual exposure settings.
 *
 * To prevent AprilTag detection from throttling the camera callback, detection runs on a
 * dedicated worker thread. The camera callback only downsamples/copies a frame when the
 * detector is ready, then immediately returns the original input Mat.
 */
@TeleOp(name = "Turret Auto Align OpMode1 - C922 MJPEG", group = "Vision")
public class TurretAutoAlignOpMode1 extends OpMode {
    private static final String WEBCAM_NAME = "Webcam 1";

    // Exact C922AbcFpsTest mode A settings.
    private static final int CAMERA_WIDTH = 1280;
    private static final int CAMERA_HEIGHT = 720;
    private static final OpenCvWebcam.StreamFormat CAMERA_FORMAT = OpenCvWebcam.StreamFormat.MJPEG;

    // Detector works on half-size frames (640x360); scale the calibrated intrinsics by 0.5.
    public static double fx = 964.925563109;
    public static double fy = 964.925563109;
    public static double cx = 635.030859523;
    public static double cy = 343.251390137;

    private static final int FIRST_FIELD_TAG = 30;
    private static final int LAST_FIELD_TAG = 45;
    private static final int PRACTICE_TAG = 20;
    // Bearing uses only the detected corner center. Do not use detector range as a measurement.
    private static final double TAG_SIZE_METERS_PLACEHOLDER = 1.0;
    private static final double DETECTOR_DECIMATION = 2.0;

    private static final double[] STEP_SIZES = {0.0001, 0.001, 0.01, 0.1};
    private static final long MAX_FRAME_AGE_MS = 300L;
    private static final long TELEMETRY_INTERVAL_NS = 200_000_000L;

    private final TurretMechanism turretMechanism = new TurretMechanism();
    private OpenCvWebcam webcam;
    private AprilTagPipeline aprilTagPipeline;

    private volatile boolean cameraOpened;
    private volatile boolean cameraError;
    private volatile boolean stopping;
    private volatile String cameraStatus = "Initializing";

    private boolean previousB;
    private int stepIndex;
    private int trackedId = -1;
    private long lastTelemetryNs;

    private volatile TargetObservation target;
    private volatile int detectionCount;
    private volatile long latestFrameTimestampNs;
    private volatile String targetStatus = "Waiting for camera frame";

    @Override
    public void init() {
        turretMechanism.init(hardwareMap);

        webcam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, WEBCAM_NAME));

        aprilTagPipeline = new AprilTagPipeline(fx, fy, cx, cy);
        webcam.setPipeline(aprilTagPipeline);

        cameraStatus = "Opening camera asynchronously";
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                if (stopping) {
                    try { webcam.closeCameraDevice(); } catch (Exception ignored) { }
                    return;
                }
                cameraOpened = true;
                try {
                    webcam.startStreaming(
                            CAMERA_WIDTH,
                            CAMERA_HEIGHT,
                            OpenCvCameraRotation.UPRIGHT,
                            CAMERA_FORMAT);
                    cameraStatus = "Streaming 1280x720 MJPEG";
                } catch (Exception e) {
                    cameraError = true;
                    cameraStatus = "startStreaming failed: " + e.getClass().getSimpleName()
                            + ": " + e.getMessage();
                }
            }

            @Override
            public void onError(int errorCode) {
                cameraError = true;
                cameraStatus = "Camera open error: " + errorCode;
            }
        });

        telemetry.addLine("C922: 1280x720 MJPEG / UPRIGHT (same as C922 test)");
        telemetry.addLine("AprilTag detection runs separately from camera streaming");
        telemetry.addLine("B=step size | D-pad left/right=kP | D-pad down/up=kD");
        telemetry.update();
    }

    @Override
    public void start() {
        turretMechanism.resetTimer();
        previousB = gamepad1.b;
    }

    @Override
    public void loop() {
        updateLatestTarget();

        if (gamepad1.b && !previousB) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }
        previousB = gamepad1.b;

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

        TargetObservation currentTarget = target;
        long frameTimestamp = latestFrameTimestampNs;
        if (currentTarget == null) {
            turretMechanism.updateBearing(-1, Double.NaN, frameTimestamp);
        } else {
            turretMechanism.updateBearing(
                    currentTarget.id,
                    currentTarget.bearingDegrees,
                    frameTimestamp);
        }

        long now = System.nanoTime();
        if (now - lastTelemetryNs >= TELEMETRY_INTERVAL_NS) {
            lastTelemetryNs = now;
            addTelemetry(step, currentTarget, frameTimestamp);
            telemetry.update();
        }
    }

    private void updateLatestTarget() {
        if (aprilTagPipeline == null) {
            target = null;
            targetStatus = "AprilTag pipeline not initialized";
            return;
        }

        AprilTagPipeline.FrameSnapshot frame = aprilTagPipeline.getLatestFrame();
        if (frame == null) {
            target = null;
            targetStatus = cameraError ? cameraStatus : "Waiting for first camera frame";
            return;
        }

        latestFrameTimestampNs = frame.captureTimeNanos;
        long ageMs = Math.max(0L,
                (System.nanoTime() - frame.captureTimeNanos) / 1_000_000L);
        detectionCount = frame.detections.length;

        if (ageMs > MAX_FRAME_AGE_MS) {
            target = null;
            trackedId = -1;
            targetStatus = "Detection too old: " + ageMs + " ms";
            return;
        }

        TargetObservation selected = selectTarget(frame.detections);
        target = selected;
        if (selected == null) {
            trackedId = -1;
            targetStatus = detectionCount == 0
                    ? "No AprilTag detected"
                    : "No allowed ID (20 or 30-45)";
        } else {
            trackedId = selected.id;
            targetStatus = "Tracking tag " + selected.id;
        }
    }

    private TargetObservation selectTarget(TargetObservation[] detections) {
        TargetObservation bestFieldTag = null;
        TargetObservation practiceTag = null;

        for (TargetObservation detection : detections) {
            if (detection == null) continue;
            if (detection.id == PRACTICE_TAG) {
                practiceTag = detection;
                continue;
            }
            if (detection.id < FIRST_FIELD_TAG || detection.id > LAST_FIELD_TAG) continue;
            if (detection.id == trackedId) return detection;
            if (bestFieldTag == null
                    || Math.abs(detection.bearingDegrees) < Math.abs(bestFieldTag.bearingDegrees)) {
                bestFieldTag = detection;
            }
        }
        return bestFieldTag != null ? bestFieldTag : practiceTag;
    }

    private void addTelemetry(double step, TargetObservation currentTarget, long frameTimestamp) {
        telemetry.addData("Camera", cameraStatus);
        telemetry.addData("Camera opened", cameraOpened);
        telemetry.addData("Camera error", cameraError);
        telemetry.addData("C922 FPS", cameraOpened && !cameraError ? webcam.getFps() : 0.0);
        telemetry.addData("Camera callback FPS", aprilTagPipeline.getCallbackFps());
        telemetry.addData("Pipeline time (ms)", cameraOpened && !cameraError
                ? webcam.getPipelineTimeMs() : 0.0);
        telemetry.addData("AprilTag detector FPS", aprilTagPipeline.getDetectorFps());
        telemetry.addData("Detector processing (ms)", aprilTagPipeline.getLastDetectorTimeMs());
        telemetry.addData("Submitted detector frames", aprilTagPipeline.getSubmittedFrames());
        telemetry.addData("Skipped camera frames", aprilTagPipeline.getSkippedFrames());
        telemetry.addData("Stream", "1280x720 MJPEG / UPRIGHT");
        telemetry.addData("Detector input", "640x360 grayscale; max 10 Hz");
        telemetry.addData("Detections", detectionCount);
        telemetry.addData("Target status", targetStatus);

        if (currentTarget != null) {
            telemetry.addData("Target ID", currentTarget.id);
            telemetry.addData("Bearing (deg)", "%.2f", currentTarget.bearingDegrees);
            telemetry.addData("Center X (detector px)", "%.1f", currentTarget.centerX);
            long ageMs = Math.max(0L,
                    (System.nanoTime() - frameTimestamp) / 1_000_000L);
            telemetry.addData("Frame age (ms)", ageMs);
        }

        if (turretMechanism.getAppliedPower() == 0.0
                && !turretMechanism.getStopReason().isEmpty()) {
            telemetry.addData("Turret stopped", turretMechanism.getStopReason());
        }
        if (turretMechanism.hasOverCurrentFault()) {
            telemetry.addLine("Turret overcurrent - motor disabled for this OpMode");
        }
        telemetry.addData("Motor power", "%.3f", turretMechanism.getAppliedPower());
        telemetry.addData("kP", "%.5f", turretMechanism.getKP());
        telemetry.addData("kD", "%.5f", turretMechanism.getKD());
        telemetry.addData("Step size", step);
    }

    @Override
    public void stop() {
        stopping = true;
        try {
            turretMechanism.stop();
        } finally {
            if (webcam != null) {
                try { webcam.stopStreaming(); } catch (Exception ignored) { }
                try { webcam.closeCameraDevice(); } catch (Exception ignored) { }
            }
            if (aprilTagPipeline != null) {
                aprilTagPipeline.close();
                aprilTagPipeline = null;
            }
        }
    }

    private static final class TargetObservation {
        final int id;
        final double bearingDegrees;
        final double centerX;

        TargetObservation(int id, double bearingDegrees, double centerX) {
            this.id = id;
            this.bearingDegrees = bearingDegrees;
            this.centerX = centerX;
        }
    }

    /**
     * Low-latency camera pipeline. It never waits for the detector. At most one frame is pending;
     * if detection is busy, newer camera frames are dropped for vision but the camera callback
     * still returns immediately so MJPEG streaming can continue at its negotiated rate.
     */
    private static final class AprilTagPipeline extends TimestampedOpenCvPipeline {
        private static final int DETECTOR_WIDTH = 640;
        private static final int DETECTOR_HEIGHT = 360;
        // Limit expensive AprilTag work to 10 Hz so it cannot starve camera streaming.
        // This is detector update rate, NOT camera streaming FPS.
        private static final long MIN_DETECTOR_INTERVAL_NS = 100_000_000L;

        private final Object frameLock = new Object();
        private Mat pendingRgba = new Mat();
        private Mat workerRgba = new Mat();
        private final Mat resizedRgba = new Mat();
        private final Mat workerGray = new Mat();

        private final double detectorFx;
        private final double detectorFy;
        private final double detectorCx;
        private final double detectorCy;

        private volatile long nativeApriltagPtr;
        private volatile boolean running = true;
        private boolean pendingReady;
        private boolean workerBusy;
        private long lastSubmittedCaptureNs;
        private long pendingTimestampNs;

        private volatile FrameSnapshot latestFrame;
        private volatile double detectorFps;
        private volatile double lastDetectorTimeMs;
        private volatile long skippedFrames;
        private volatile long submittedFrames;
        private volatile double callbackFps;
        private long callbackWindowStartNs;
        private long callbackWindowFrames;

        private final Thread detectorThread;

        AprilTagPipeline(double fxValue, double fyValue, double cxValue, double cyValue) {
            detectorFx = fxValue * 0.5;
            detectorFy = fyValue * 0.5;
            detectorCx = cxValue * 0.5;
            detectorCy = cyValue * 0.5;

            nativeApriltagPtr = AprilTagDetectorJNI.createApriltagDetector(
                    AprilTagDetectorJNI.TagFamily.TAG_36h11.string,
                    2,
                    2);
            if (nativeApriltagPtr == 0L) {
                throw new IllegalStateException("Could not create native AprilTag detector");
            }
            // Higher decimation reduces detector CPU load. Long-range detection may be affected.
            AprilTagDetectorJNI.setApriltagDetectorDecimation(nativeApriltagPtr, 4.0F);

            detectorThread = new Thread(this::detectorLoop, "C922-AprilTag-Worker");
            detectorThread.setDaemon(true);
            detectorThread.start();
        }

        @Override
        public Mat processFrame(Mat input, long captureTimeNanos) {
            updateCallbackFps();
            if (!running || input == null || input.empty()) return input;

            // Keep expensive detector submissions to 10 Hz. This leaves CPU time for the
            // 60 Hz camera callback and robot-control loop.
            long captureNs = captureTimeNanos > 0L ? captureTimeNanos : System.nanoTime();
            if (lastSubmittedCaptureNs != 0L
                    && captureNs - lastSubmittedCaptureNs < MIN_DETECTOR_INTERVAL_NS) {
                skippedFrames++;
                return input;
            }

            // Important: do not resize or convert to grayscale on the camera callback thread.
            // Copy only one selected frame; all image processing runs on the worker thread.
            synchronized (frameLock) {
                if (!running || pendingReady || workerBusy) {
                    skippedFrames++;
                    return input;
                }
                input.copyTo(pendingRgba);
                pendingTimestampNs = captureNs;
                lastSubmittedCaptureNs = captureNs;
                pendingReady = true;
                submittedFrames++;
                frameLock.notifyAll();
            }
            return input;
        }

        private void detectorLoop() {
            long fpsWindowStart = System.nanoTime();
            int completedInWindow = 0;

            while (running) {
                Mat frameToProcess;
                long timestamp;
                synchronized (frameLock) {
                    while (running && !pendingReady) {
                        try {
                            frameLock.wait(100L);
                        } catch (InterruptedException ignored) {
                            if (!running) return;
                        }
                    }
                    if (!running) break;

                    Mat temp = workerRgba;
                    workerRgba = pendingRgba;
                    pendingRgba = temp;
                    frameToProcess = workerRgba;
                    timestamp = pendingTimestampNs;
                    pendingReady = false;
                    workerBusy = true;
                }

                long startedNs = System.nanoTime();
                try {
                    // All expensive image operations are performed away from processFrame().
                    Imgproc.resize(frameToProcess, resizedRgba,
                            new Size(DETECTOR_WIDTH, DETECTOR_HEIGHT),
                            0.0, 0.0, Imgproc.INTER_AREA);
                    Imgproc.cvtColor(resizedRgba, workerGray, Imgproc.COLOR_RGBA2GRAY);

                    ArrayList<AprilTagDetection> found = AprilTagDetectorJNI.runAprilTagDetectorSimple(
                            nativeApriltagPtr,
                            workerGray,
                            TAG_SIZE_METERS_PLACEHOLDER,
                            detectorFx,
                            detectorFy,
                            detectorCx,
                            detectorCy);

                    TargetObservation[] observations = new TargetObservation[found.size()];
                    int validCount = 0;
                    for (AprilTagDetection detection : found) {
                        if (detection == null || detection.corners == null
                                || detection.corners.length < 4) {
                            continue;
                        }

                        double centerX = 0.0;
                        for (Point corner : detection.corners) centerX += corner.x;
                        centerX /= detection.corners.length;

                        // Positive bearing means the tag appears left of the optical center.
                        double bearing = Math.toDegrees(
                                Math.atan2(detectorCx - centerX, detectorFx));
                        if (Double.isFinite(bearing)) {
                            observations[validCount++] =
                                    new TargetObservation(detection.id, bearing, centerX);
                        }
                    }

                    if (validCount != observations.length) {
                        TargetObservation[] compact = new TargetObservation[validCount];
                        System.arraycopy(observations, 0, compact, 0, validCount);
                        observations = compact;
                    }
                    latestFrame = new FrameSnapshot(timestamp, observations);
                } catch (Throwable detectorError) {
                    // Keep the camera stream alive if a detector frame fails.
                } finally {
                    lastDetectorTimeMs = (System.nanoTime() - startedNs) / 1_000_000.0;
                    completedInWindow++;
                    long now = System.nanoTime();
                    long elapsed = now - fpsWindowStart;
                    if (elapsed >= 1_000_000_000L) {
                        detectorFps = completedInWindow * 1_000_000_000.0 / elapsed;
                        completedInWindow = 0;
                        fpsWindowStart = now;
                    }
                    synchronized (frameLock) {
                        workerBusy = false;
                        frameLock.notifyAll();
                    }
                }
            }
        }

        private void updateCallbackFps() {
            long now = System.nanoTime();
            if (callbackWindowStartNs == 0L) {
                callbackWindowStartNs = now;
                callbackWindowFrames = 0L;
            }
            callbackWindowFrames++;
            long elapsed = now - callbackWindowStartNs;
            if (elapsed >= 1_000_000_000L) {
                callbackFps = callbackWindowFrames * 1_000_000_000.0 / elapsed;
                callbackWindowFrames = 0L;
                callbackWindowStartNs = now;
            }
        }

        FrameSnapshot getLatestFrame() { return latestFrame; }
        double getDetectorFps() { return detectorFps; }
        double getLastDetectorTimeMs() { return lastDetectorTimeMs; }
        double getCallbackFps() { return callbackFps; }
        long getSkippedFrames() { return skippedFrames; }
        long getSubmittedFrames() { return submittedFrames; }

        void close() {
            synchronized (frameLock) {
                running = false;
                frameLock.notifyAll();
            }
            detectorThread.interrupt();
            try {
                detectorThread.join(2000L);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }

            // Never release native objects while the worker may still be using them.
            if (!detectorThread.isAlive()) {
                long ptr = nativeApriltagPtr;
                nativeApriltagPtr = 0L;
                if (ptr != 0L) {
                    AprilTagDetectorJNI.releaseApriltagDetector(ptr);
                }
                pendingRgba.release();
                workerRgba.release();
                resizedRgba.release();
                workerGray.release();
            }
        }

        private static final class FrameSnapshot {
            final long captureTimeNanos;
            final TargetObservation[] detections;

            FrameSnapshot(long captureTimeNanos, TargetObservation[] detections) {
                this.captureTimeNanos = captureTimeNanos;
                this.detections = detections;
            }
        }
    }
}
