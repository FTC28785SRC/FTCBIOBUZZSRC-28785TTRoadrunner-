/*
 * BallBlobPipeline - shared base for the Control Hub ball detector
 * (turret/BallDetectorPipeline.java).
 * Everything identical lives here:
 *   - BallColor + BallBlob
 *   - bestOf() / getDetections() candidate API
 *   - suspend / resume / suspendDetection / resumeDetection control
 *   - the VisionProcessor loop contract: processFrame() gating, blob
 *     normalization, snapshot hand-off, and the Canvas live-view overlay
 *   - contour -> shape/size gate -> blob extraction (blobsFromMask)
 *
 * Subclasses implement only their per-color math:
 *   expectArea(BallColor)  - "typical real-ball area" per color
 *   findBlobs(input, out)  - threshold the frame, call blobsFromMask() per
 *                            color, append BallBlobs to `out`
 *
 * Threading: `suspend`/`detect` are written by the OpMode thread and read by
 * the VisionProcessor thread every frame, so they are volatile. `detections`
 * is swapped under `lock` and only read through bestOf()/getDetections().
 */
package org.firstinspires.ftc.teamcode.turret;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.imgproc.Imgproc;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;

public abstract class BallBlobPipeline implements VisionProcessor {

    public enum BallColor { YELLOW, RED, BLUE }

    /** One detected ball candidate for the OpMode. */
    public static class BallBlob {
        public final BallColor color;
        public final Rect   rect;
        public final double area;
        public final double cx, cy;
        public double cxNorm = 0, cyNorm = 0, wNorm = 0, hNorm = 0;

        BallBlob(BallColor c, Rect r, double a) {
            color = c;
            rect = r;
            area = a;
            cx = r.x + r.width / 2.0;
            cy = r.y + r.height / 2.0;
        }

        void normalize(int frameW, int frameH) {
            cxNorm = cx / frameW;
            cyNorm = cy / frameH;
            wNorm = rect.width / (double) frameW;
            hNorm = rect.height / (double) frameH;
        }
    }

    protected static final boolean USE_MORPH = true;    // close small gaps

    private volatile boolean suspend = false;
    private volatile boolean detect  = true;
    private volatile int frameWidth = 1;
    private volatile int frameHeight = 1;
    private final Object lock = new Object();
    private List<BallBlob> detections = new ArrayList<>();

    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();
    private final Paint crosshairPaint = new Paint();
    private final RectF box = new RectF();

    protected BallBlobPipeline() {
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(3f);
        textPaint.setStyle(Paint.Style.FILL);
        textPaint.setTextSize(22f);
        crosshairPaint.setColor(Color.WHITE);
        crosshairPaint.setStrokeWidth(2f);
    }

    /** Typical real-ball contour area per color (px at camera resolution). */
    protected abstract double expectArea(BallColor c);

    /** Extract this track's color candidates into `out` (only called while detection is active). */
    protected abstract void findBlobs(Mat input, List<BallBlob> out);

    /** Override to show a center crosshair for reading an object's HSV during tuning. */
    protected boolean drawCenterCrosshair() {
        return false;
    }

    /** Most ball-like detected blob of a color (candidate, not ground truth). */
    public BallBlob bestOf(BallColor color) {
        BallBlob best = null;
        double bestCost = Double.MAX_VALUE;
        synchronized (lock) {
            for (BallBlob b : detections) {
                if (b.color != color) continue;
                double fill = b.area / (double) (b.rect.width * b.rect.height);
                double cost = Math.abs(b.area / expectArea(color) - 1.0)
                        + 4.0 * (1.0 - fill);
                if (cost < bestCost) {
                    bestCost = cost;
                    best = b;
                }
            }
        }
        return best;
    }

    public List<BallBlob> getDetections() {
        synchronized (lock) {
            return new ArrayList<>(detections);
        }
    }

    public void suspendDetection() { detect = false; }
    public void resumeDetection()  { detect = true; }
    public void suspend()          { suspend = true; }
    public void resume()           { suspend = false; }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = Math.max(1, width);
        frameHeight = Math.max(1, height);
    }

    @Override
    public Object processFrame(Mat input, long captureTimeNanos) {
        if (suspend) {
            return null;
        }
        frameWidth = Math.max(1, input.cols());
        frameHeight = Math.max(1, input.rows());

        List<BallBlob> out = new ArrayList<>();
        if (detect) {
            findBlobs(input, out);
            for (BallBlob b : out) {
                b.normalize(frameWidth, frameHeight);
            }
        }

        synchronized (lock) {
            detections = out;
        }
        return detect ? out : null;
    }

    @Override
    @SuppressWarnings("unchecked")
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        if (drawCenterCrosshair()) {
            float cx = frameWidth * 0.5f * scaleBmpPxToCanvasPx;
            float cy = frameHeight * 0.5f * scaleBmpPxToCanvasPx;
            float arm = 14f * scaleCanvasDensity;
            canvas.drawLine(cx - arm, cy, cx + arm, cy, crosshairPaint);
            canvas.drawLine(cx, cy - arm, cx, cy + arm, crosshairPaint);
        }
        if (!(userContext instanceof List)) {
            return;
        }
        List<BallBlob> blobs = (List<BallBlob>) userContext;
        for (BallBlob b : blobs) {
            int col = b.color == BallColor.YELLOW ? Color.YELLOW
                    : b.color == BallColor.RED    ? Color.RED
                    : Color.BLUE;
            boxPaint.setColor(col);
            textPaint.setColor(col);
            box.set(b.rect.x * scaleBmpPxToCanvasPx,
                    b.rect.y * scaleBmpPxToCanvasPx,
                    (b.rect.x + b.rect.width) * scaleBmpPxToCanvasPx,
                    (b.rect.y + b.rect.height) * scaleBmpPxToCanvasPx);
            canvas.drawRect(box, boxPaint);
            double aspect = (double) b.rect.width / b.rect.height;
            double fill = b.area / ((double) b.rect.width * b.rect.height);
            String label = String.format(Locale.US, "%s %.0fpx a=%.2f f=%.2f",
                    b.color.name(), b.area, aspect, fill);
            canvas.drawText(label, box.left, Math.max(box.top - 6f, 20f), textPaint);
        }
    }

    /** Morph + contour extraction + shape/size gating.
     *  A subclass builds a per-color mask with its own threshold math, then
     *  calls this. Ownership of `mask` transfers here (it is released). */
    protected void blobsFromMask(Mat mask, BallColor color,
                                 double minAreaPx, double maxAreaPx,
                                 double minAspect, double maxAspect,
                                 double minFill, double maxFill,
                                 List<BallBlob> out) {
        if (USE_MORPH) {
            Mat el = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE,
                    new org.opencv.core.Size(5, 5));
            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, el);
            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, el);
            el.release();
        }
        List<MatOfPoint> contours = new ArrayList<>();
        Mat hier = new Mat();
        Imgproc.findContours(mask, contours, hier, Imgproc.RETR_EXTERNAL,
                Imgproc.CHAIN_APPROX_SIMPLE);
        hier.release();
        mask.release();
        for (MatOfPoint ct : contours) {
            double area = Imgproc.contourArea(ct);
            Rect r = Imgproc.boundingRect(ct);
            ct.release();
            if (area < minAreaPx || area > maxAreaPx) continue;
            if (r.width <= 0 || r.height <= 0) continue;
            double aspect = (double) r.width / r.height;
            if (aspect < minAspect || aspect > maxAspect) continue;
            double fill = area / (double) (r.width * r.height);
            if (fill < minFill || fill > maxFill) continue;
            out.add(new BallBlob(color, r, area));
        }
    }
}
