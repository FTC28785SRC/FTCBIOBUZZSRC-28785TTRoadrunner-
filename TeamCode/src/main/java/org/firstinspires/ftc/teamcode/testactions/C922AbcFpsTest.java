package org.firstinspires.ftc.teamcode.testactions;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvWebcam;
import org.openftc.easyopencv.TimestampedOpenCvPipeline;
import org.opencv.core.Mat;

import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import java.util.concurrent.TimeUnit;

/**
 * C922 A/B/C camera diagnostic.
 *
 * Gamepad 1:
 *   A = 1280x720 MJPEG
 *   B = 640x480 MJPEG
 *   X = 1280x720 YUY2 (only if the camera/driver supports this mode)
 *   Y = reset measurement counters
 *
 * Important:
 * - EasyOpenCV startStreaming() does not accept a requested-FPS argument.
 * - The FTC UVC stack chooses/negotiates the frame interval for the selected
 *   resolution and stream format. Check Robot Controller log for getStreamControl.
 * - TimestampedOpenCvPipeline's timestamp is supplied by the FTC camera stack;
 *   it is not an independent sensor-clock measurement.
 */
@TeleOp(name = "C922 A-B-C FPS Test", group = "Camera")
public class C922AbcFpsTest extends LinearOpMode {

    private enum Mode {
        MJPEG_720("A: 1280x720 MJPEG", 1280, 720, OpenCvWebcam.StreamFormat.MJPEG),
        MJPEG_480("B: 640x480 MJPEG", 640, 480, OpenCvWebcam.StreamFormat.MJPEG),
        YUY2_720("X: 1280x720 YUY2", 1280, 720, OpenCvWebcam.StreamFormat.YUY2);

        final String label;
        final int width;
        final int height;
        final OpenCvWebcam.StreamFormat format;

        Mode(String label, int width, int height, OpenCvWebcam.StreamFormat format) {
            this.label = label;
            this.width = width;
            this.height = height;
            this.format = format;
        }
    }

    private OpenCvWebcam webcam;
    private final FpsPipeline pipeline = new FpsPipeline();

    private volatile boolean cameraOpened = false;
    private volatile boolean cameraError = false;
    private volatile String status = "Initializing";
    private volatile Mode activeMode = Mode.MJPEG_720;

    private boolean previousA;
    private boolean previousB;
    private boolean previousX;
    private boolean previousY;
    private volatile int restartCount = 0;
    private volatile String restartStatus = "Not restarted";

    @Override
    public void runOpMode() {
        WebcamName cameraName = hardwareMap.get(WebcamName.class, "Webcam 1");
        webcam = OpenCvCameraFactory.getInstance().createWebcam(cameraName);
        webcam.setPipeline(pipeline);

        openCamera();

        telemetry.addLine("C922 A/B/C FPS Test");
        telemetry.addLine("A=720p MJPEG | B=480p MJPEG | X=720p YUY2");
        telemetry.addLine("Wait for camera to open, then press START.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;

            if (a && !previousA) {
                switchMode(Mode.MJPEG_720);
            } else if (b && !previousB) {
                switchMode(Mode.MJPEG_480);
            } else if (x && !previousX) {
                switchMode(Mode.YUY2_720);
            } else if (y && !previousY) {
                pipeline.resetStats();
                status = "Statistics reset";
            }

            previousA = a;
            previousB = b;
            previousX = x;
            previousY = y;

            telemetry.addData("Mode", activeMode.label);
            telemetry.addData("Status", status);
            telemetry.addData("Camera opened", cameraOpened);
            telemetry.addData("Camera error", cameraError);

            telemetry.addData("Timestamp FPS", "%.2f", pipeline.getTimestampFps());
            telemetry.addData("Callback FPS", "%.2f", pipeline.getCallbackFps());
            telemetry.addData("EasyOpenCV FPS", "%.2f",
                    cameraOpened ? webcam.getFps() : 0.0);
            telemetry.addData("Frames", pipeline.getFrameCount());
            telemetry.addData("Average gap", "%.2f ms", pipeline.getAverageGapMs());
            telemetry.addData("Last gap", "%.2f ms", pipeline.getLastGapMs());

            if (cameraOpened) {
                telemetry.addData("Pipeline time", "%.2f ms",
                        (double) webcam.getPipelineTimeMs());
                telemetry.addData("Total frame time", "%.2f ms",
                        (double) webcam.getTotalFrameTimeMs());
            }

            telemetry.addLine("A=720p MJPEG | B=480p MJPEG | X=720p YUY2 | Y=Reset");
            telemetry.update();
            sleep(100);
        }

        try {
            webcam.stopStreaming();
        } catch (Exception ignored) {
        }
        try {
            webcam.closeCameraDevice();
        } catch (Exception ignored) {
        }
    }

    private void openCamera() {
        cameraOpened = false;
        cameraError = false;
        status = "Opening camera";

        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                cameraOpened = true;
                startMode(activeMode);
            }

            @Override
            public void onError(int errorCode) {
                cameraError = true;
                status = "Camera open error: " + errorCode;
            }
        });
    }

    private void switchMode(Mode newMode) {
        if (!cameraOpened) {
            status = "Camera is not open";
            return;
        }
        if (newMode == activeMode) {
            pipeline.resetStats();
            status = "Statistics reset: " + newMode.label;
            return;
        }

        status = "Switching to " + newMode.label;
        activeMode = newMode;

        try {
            webcam.stopStreaming();
            pipeline.resetStats();
            startMode(newMode);
        } catch (Exception e) {
            status = "Switch failed: " + e.getClass().getSimpleName();
        }
    }


    private void startMode(Mode mode) {
        try {
            webcam.startStreaming(
                    mode.width,
                    mode.height,
                    OpenCvCameraRotation.UPRIGHT,
                    mode.format
            );
            pipeline.resetStats();
            status = "Streaming: " + mode.label;
        } catch (Exception e) {
            status = "Start failed: " + e.getClass().getSimpleName()
                    + " - " + e.getMessage();
        }
    }

    private void applyCameraSettings() {
        try {
            ExposureControl exposure = webcam.getExposureControl();

            telemetry.addData("Exposure supported",
                    exposure.isExposureSupported());

            // Ưu tiên khóa thời gian phơi sáng
            if (exposure.isModeSupported(ExposureControl.Mode.Manual)) {
                boolean modeSet =
                        exposure.setMode(ExposureControl.Mode.Manual);

                sleep(100);

                boolean exposureSet =
                        exposure.setExposure(10, TimeUnit.MILLISECONDS);

                telemetry.addData("Manual mode set", modeSet);
                telemetry.addData("Exposure set", exposureSet);
                telemetry.addData("Exposure actual",
                        exposure.getExposure(TimeUnit.MILLISECONDS) + " ms");
            } else {
                telemetry.addLine("Manual exposure not supported");
                exposure.setAePriority(false);
            }

        } catch (Exception e) {
            telemetry.addData("Camera control error", e.getMessage());
        }

        telemetry.update();
    }

    private static class FpsPipeline extends TimestampedOpenCvPipeline {
        private final AtomicLong frameCount = new AtomicLong(0);
        private final AtomicLong timestampIntervals = new AtomicLong(0);
        private final AtomicReference<Double> timestampFps =
                new AtomicReference<>(0.0);
        private final AtomicReference<Double> callbackFps =
                new AtomicReference<>(0.0);
        private final AtomicReference<Double> averageGapMs =
                new AtomicReference<>(0.0);
        private final AtomicReference<Double> lastGapMs =
                new AtomicReference<>(0.0);

        private volatile long firstCaptureNs;
        private volatile long previousCaptureNs;
        private volatile long callbackWindowStartNs;
        private volatile long callbackWindowFrames;
        private volatile long gapSumNs;

        @Override
        public Mat processFrame(Mat input, long captureTimeNanos) {
            long count = frameCount.incrementAndGet();
            long now = System.nanoTime();

            if (previousCaptureNs != 0 && captureTimeNanos > previousCaptureNs) {
                long gap = captureTimeNanos - previousCaptureNs;
                lastGapMs.set(gap / 1_000_000.0);
                gapSumNs += gap;
                long intervals = timestampIntervals.incrementAndGet();

                if (firstCaptureNs != 0 && intervals > 0) {
                    long span = captureTimeNanos - firstCaptureNs;
                    if (span > 0) {
                        timestampFps.set(intervals * 1_000_000_000.0 / span);
                        averageGapMs.set((gapSumNs / (double) intervals) / 1_000_000.0);
                    }
                }
            } else if (previousCaptureNs == 0) {
                firstCaptureNs = captureTimeNanos;
            }
            previousCaptureNs = captureTimeNanos;

            if (callbackWindowStartNs == 0) {
                callbackWindowStartNs = now;
                callbackWindowFrames = 0;
            }
            callbackWindowFrames++;
            long elapsed = now - callbackWindowStartNs;
            if (elapsed >= 1_000_000_000L) {
                callbackFps.set(callbackWindowFrames * 1_000_000_000.0 / elapsed);
                callbackWindowStartNs = now;
                callbackWindowFrames = 0;
            }

            return input;
        }

        void resetStats() {
            frameCount.set(0);
            timestampIntervals.set(0);
            timestampFps.set(0.0);
            callbackFps.set(0.0);
            averageGapMs.set(0.0);
            lastGapMs.set(0.0);
            firstCaptureNs = 0;
            previousCaptureNs = 0;
            callbackWindowStartNs = 0;
            callbackWindowFrames = 0;
            gapSumNs = 0;
        }

        long getFrameCount() { return frameCount.get(); }
        double getTimestampFps() { return timestampFps.get(); }
        double getCallbackFps() { return callbackFps.get(); }
        double getAverageGapMs() { return averageGapMs.get(); }
        double getLastGapMs() { return lastGapMs.get(); }
    }
}
