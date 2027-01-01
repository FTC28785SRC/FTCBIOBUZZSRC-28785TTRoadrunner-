package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

/**
 * Turret PD controller. Keeps the existing VisionPortal update(AprilTagDetection) API and adds
 * updateBearing(...) so an EasyOpenCV/OpenFTC AprilTag pipeline can feed the same controller.
 */
public class TurretMechanism {
    private static final double STOP_TOLERANCE_DEGREES = 1.5;
    private static final double START_TOLERANCE_DEGREES = 2.5;
    private static final double MIN_POWER = 0.08;
    private static final double MAX_POWER = 0.28;
    private static final double MAX_SLEW_RATE_PER_SEC = 1.2;
    private static final double DERIVATIVE_FILTER_ALPHA = 0.4;
    private static final long MAX_FRAME_AGE_NS = 500_000_000L;
    private static final long CURRENT_CHECK_INTERVAL_NS = 100_000_000L;
    private static final int OVER_CURRENT_STRIKES_LIMIT = 3;

    private DcMotorEx turretMotor;
    private double appliedPower;
    private double targetPower;
    private long previousFrameNs;
    private long lastPowerUpdateNs;
    private long lastCurrentCheckNs;
    private int previousId = -1;
    private int overCurrentStrikes;
    private boolean overCurrent;
    private boolean isSettled;
    private double kP = 0.018;
    private double kD = 0.0015;
    private double lastError;
    private double filteredDerivative;
    private String stopReason = "";

    public void init(HardwareMap hardwareMap) {
        turretMotor = MecanumDrive.TURRET.get(hardwareMap);
        turretMotor.setPower(0.0);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        appliedPower = 0.0;
        targetPower = 0.0;
        previousFrameNs = 0;
        lastPowerUpdateNs = 0;
        lastCurrentCheckNs = 0;
        previousId = -1;
        overCurrentStrikes = 0;
        overCurrent = false;
        isSettled = false;
        lastError = 0.0;
        filteredDerivative = 0.0;
        stopReason = "";
    }

    public double getKP() { return kP; }
    public void setKP(double newKP) { kP = newKP; }
    public double getKD() { return kD; }
    public void setKD(double newKD) { kD = newKD; }
    public boolean hasOverCurrentFault() { return overCurrent; }
    public double getAppliedPower() { return appliedPower; }
    public String getStopReason() { return stopReason; }

    public void resetTimer() {
        previousFrameNs = 0;
        lastPowerUpdateNs = 0;
        previousId = -1;
        overCurrentStrikes = 0;
        targetPower = 0.0;
        isSettled = false;
        filteredDerivative = 0.0;
    }

    /** Existing FTC VisionPortal entry point; retained for compatibility with old OpModes. */
    public void update(AprilTagDetection target) {
        if (target == null) {
            updateObservation(-1, Double.NaN, 0L, false);
            return;
        }
        if (target.ftcPose == null) {
            updateObservation(-1, Double.NaN, target.frameAcquisitionNanoTime, true);
            return;
        }
        int id = target instanceof AprilTagSingleDetection
                ? ((AprilTagSingleDetection) target).id : -1;
        updateObservation(id, target.ftcPose.bearing, target.frameAcquisitionNanoTime, true);
    }

    /**
     * EasyOpenCV entry point. Pass ID, bearing in degrees, and the frame timestamp supplied to
     * TimestampedOpenCvPipeline.processFrame(). Pass id=-1 when no accepted tag is visible.
     */
    public void updateBearing(int id, double bearingDegrees, long frameAcquisitionNanoTime) {
        updateObservation(id, bearingDegrees, frameAcquisitionNanoTime, id >= 0);
    }

    private void updateObservation(int id, double bearingDegrees, long frameNs, boolean targetPresent) {
        long now = System.nanoTime();

        if (!overCurrent && appliedPower != 0.0
                && now - lastCurrentCheckNs >= CURRENT_CHECK_INTERVAL_NS) {
            lastCurrentCheckNs = now;
            if (turretMotor != null && turretMotor.isOverCurrent()) {
                overCurrentStrikes++;
                if (overCurrentStrikes >= OVER_CURRENT_STRIKES_LIMIT) {
                    overCurrent = true;
                }
            } else {
                overCurrentStrikes = 0;
            }
        }

        if (overCurrent) {
            stop("Overcurrent fault");
            return;
        }
        if (!targetPresent) {
            stop("No target tag");
            return;
        }
        if (!Double.isFinite(bearingDegrees)) {
            stop("Target tag has no usable bearing");
            return;
        }
        if (frameNs <= 0L || now - frameNs > MAX_FRAME_AGE_NS) {
            stop(frameNs <= 0L ? "Invalid camera frame timestamp" : "Stale camera frame");
            return;
        }

        if (frameNs != previousFrameNs) {
            double error = bearingDegrees;
            double absError = Math.abs(error);
            long elapsedNs = frameNs - previousFrameNs;

            if (id == previousId && previousFrameNs != 0L
                    && elapsedNs > 0L && elapsedNs <= MAX_FRAME_AGE_NS) {
                double rawDerivative = (error - lastError) / (elapsedNs * 1e-9);
                filteredDerivative = DERIVATIVE_FILTER_ALPHA * rawDerivative
                        + (1.0 - DERIVATIVE_FILTER_ALPHA) * filteredDerivative;
            } else {
                filteredDerivative = 0.0;
            }

            if (absError <= STOP_TOLERANCE_DEGREES
                    || (isSettled && absError < START_TOLERANCE_DEGREES)) {
                isSettled = true;
                targetPower = 0.0;
                stopReason = "Within angle tolerance";
            } else {
                isSettled = false;
                double rawPower = kP * error + kD * filteredDerivative;
                if (rawPower == 0.0) {
                    targetPower = 0.0;
                    stopReason = "Zero control output (check kP/kD)";
                } else {
                    targetPower = Math.abs(rawPower) < MIN_POWER
                            ? Math.copySign(MIN_POWER, rawPower)
                            : Range.clip(rawPower, -MAX_POWER, MAX_POWER);
                    stopReason = "";
                }
            }

            previousFrameNs = frameNs;
            previousId = id;
            lastError = error;
        }

        if (targetPower == 0.0) {
            lastPowerUpdateNs = now;
            applyPower(0.0);
            return;
        }
        double dt = lastPowerUpdateNs == 0L
                ? 0.0
                : Range.clip((now - lastPowerUpdateNs) * 1e-9, 0.0, 0.1);
        lastPowerUpdateNs = now;
        double maxStep = MAX_SLEW_RATE_PER_SEC * dt;
        double nextPower = appliedPower
                + Range.clip(targetPower - appliedPower, -maxStep, maxStep);
        applyPower(nextPower);
    }

    private void applyPower(double power) {
        if (turretMotor == null) return;
        if (appliedPower != power) {
            if (appliedPower == 0.0 && power != 0.0) {
                lastCurrentCheckNs = System.nanoTime();
                overCurrentStrikes = 0;
            }
            turretMotor.setPower(power);
            appliedPower = power;
        }
    }

    private void stop(String reason) {
        stopReason = reason;
        applyPower(0.0);
        resetTimer();
    }

    public void stop() {
        stop("");
    }
}
