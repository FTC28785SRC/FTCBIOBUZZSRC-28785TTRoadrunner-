/*
 * Hive Vision — Control Hub track (OpenCV, no model)
 * Color-threshold ball detector for FTC. Runs on the Control Hub via
 * VisionPortal (VisionProcessor), no coprocessor required. The shared
 * candidate API, threading, and contour gating live in BallBlobPipeline;
 * this class supplies only the HSV color math.
 *
 * Defaults are from the Webcam Tuning Guide (1920x1080), with pixel-area
 * gates scaled by (1280*720)/(1920*1080) = 4/9 for 1280x720.
 * All bounds below are live-tunable in FTC Dashboard under BallDetectorPipeline.
 *
 * OpenCV HSV scale: H 0..180, S 0..255, V 0..255.
 * Red uses two H segments because hue wraps around 0/180.
 */
package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.config.Config;

import java.util.List;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

@Config
public class BallDetectorPipeline extends BallBlobPipeline {

    /* ------------------------------------------------------------------
     * 1) Live-tunable HSV ranges (OpenCV H 0..180, S/V 0..255).
     * ----------------------------------------------------------------*/
    public static double YELLOW_H_LO = 9;
    public static double YELLOW_H_HI = 33;
    public static double YELLOW_S_LO = 90;
    public static double YELLOW_S_HI = 255;
    public static double YELLOW_V_LO = 45;
    public static double YELLOW_V_HI = 238;

    public static double RED_H_LO_A = 0;
    public static double RED_H_HI_A = 15;
    public static double RED_H_LO_B = 170;
    public static double RED_H_HI_B = 180;
    public static double RED_S_LO = 81;
    public static double RED_S_HI = 255;
    public static double RED_V_LO = 45;
    public static double RED_V_HI = 232;

    public static double BLUE_H_LO = 102;
    public static double BLUE_H_HI = 128;
    public static double BLUE_S_LO = 80;
    public static double BLUE_S_HI = 255;
    public static double BLUE_V_LO = 45;
    public static double BLUE_V_HI = 247;

    /* ------------------------------------------------------------------
     * 2) Shape/size gates (scaled for 1280x720; for 640x480 multiply 1920x1080
     *    defaults by 4/27 -> MIN 133, MAX 1778, EXPECT Y 519 / R 622 / B 622).
     * ----------------------------------------------------------------*/
    public static int MIN_AREA_PX = 400;
    public static int MAX_AREA_PX = 5333;
    public static double MIN_ASPECT = 0.71;
    public static double MAX_ASPECT = 1.4;
    public static double MIN_FILL = 0.5;
    public static double MAX_FILL = 1.3;

    /** Typical real-ball contour area per color (px at 1280x720). */
    public static double EXPECT_YELLOW_AREA = 1556;
    public static double EXPECT_RED_AREA = 1867;
    public static double EXPECT_BLUE_AREA = 1867;

    /** Draws a center crosshair on the preview so you can read an object's HSV directly. */
    public static boolean SHOW_CENTER_CROSSHAIR = true;

    private final Mat rgb = new Mat();
    private final Mat hsv = new Mat();
    private volatile double[] centerHsv = new double[]{0, 0, 0};

    /** Mean HSV (H 0..180, S 0..255, V 0..255) of a small patch at the center of the latest frame. */
    public double[] getCenterHsv() {
        return centerHsv;
    }

    @Override
    protected boolean drawCenterCrosshair() {
        return SHOW_CENTER_CROSSHAIR;
    }

    @Override
    protected double expectArea(BallColor c) {
        switch (c) {
            case YELLOW: return EXPECT_YELLOW_AREA;
            case BLUE:   return EXPECT_BLUE_AREA;
            default:     return EXPECT_RED_AREA;
        }
    }

    @Override
    protected void findBlobs(Mat input, List<BallBlob> out) {
        if (input.channels() == 4) {
            Imgproc.cvtColor(input, rgb, Imgproc.COLOR_RGBA2RGB);
            Imgproc.cvtColor(rgb, hsv, Imgproc.COLOR_RGB2HSV);
        } else {
            Imgproc.cvtColor(input, hsv, Imgproc.COLOR_RGB2HSV);
        }

        sampleCenterHsv(hsv);

        maskAndFind(hsv, BallColor.YELLOW,
                new Scalar(YELLOW_H_LO, YELLOW_S_LO, YELLOW_V_LO),
                new Scalar(YELLOW_H_HI, YELLOW_S_HI, YELLOW_V_HI),
                null, null, out);
        maskAndFind(hsv, BallColor.RED,
                new Scalar(RED_H_LO_A, RED_S_LO, RED_V_LO),
                new Scalar(RED_H_HI_A, RED_S_HI, RED_V_HI),
                new Scalar(RED_H_LO_B, RED_S_LO, RED_V_LO),
                new Scalar(RED_H_HI_B, RED_S_HI, RED_V_HI),
                out);
        maskAndFind(hsv, BallColor.BLUE,
                new Scalar(BLUE_H_LO, BLUE_S_LO, BLUE_V_LO),
                new Scalar(BLUE_H_HI, BLUE_S_HI, BLUE_V_HI),
                null, null, out);
    }

    private void sampleCenterHsv(Mat hsvFrame) {
        if (hsvFrame.cols() < 5 || hsvFrame.rows() < 5) {
            return;
        }
        int size = 10;
        int x = Math.max(0, hsvFrame.cols() / 2 - size / 2);
        int y = Math.max(0, hsvFrame.rows() / 2 - size / 2);
        int w = Math.min(size, hsvFrame.cols() - x);
        int h = Math.min(size, hsvFrame.rows() - y);
        Mat patch = hsvFrame.submat(new Rect(x, y, w, h));
        Scalar mean = Core.mean(patch);
        patch.release();
        centerHsv = new double[]{mean.val[0], mean.val[1], mean.val[2]};
    }

    private void maskAndFind(Mat hsvFrame, BallColor color, Scalar loA, Scalar hiA,
                             Scalar loB, Scalar hiB, List<BallBlob> out) {
        Mat mask = new Mat();
        if (loB != null) { // red wrap: union of two segments
            Mat m2 = new Mat();
            Core.inRange(hsvFrame, loA, hiA, mask);
            Core.inRange(hsvFrame, loB, hiB, m2);
            Core.bitwise_or(mask, m2, mask);
            m2.release();
        } else {
            Core.inRange(hsvFrame, loA, hiA, mask);
        }
        blobsFromMask(mask, color, MIN_AREA_PX, MAX_AREA_PX,
                MIN_ASPECT, MAX_ASPECT, MIN_FILL, MAX_FILL, out);
    }
}
