package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Encoder-controlled turret motor subsystem with signed travel limits of -270 to +270 degrees
 * and conservative low-speed control.
 *
 * <p>Because motor encoders are relative, motion stays locked until the turret is anchored once
 * at a known physical heading via {@link #zeroHeadingAtCurrentPosition()} or
 * {@link #setKnownHeadingAtCurrentPosition(double)}. All targets and readings stay in the same
 * continuous signed coordinate (never wrapped modulo 360), so homing always unwinds back to
 * {@value #HOME_HEADING_DEGREES} degrees instead of twisting cables further.
 *
 * <p>Sign convention matches FTC SDK {@code AprilTagPoseFtc#bearing}: positive heading is
 * counter-clockwise when viewed from above, and positive bearing means the target is to the left
 * (requires counter-clockwise rotation). Flip {@link #MOTOR_REVERSED} if positive motor power
 * makes heading decrease; flip {@link #TRACKING_DIRECTION} between {@code 1.0} and {@code -1.0}
 * if AprilTag tracking turns away from a target.
 */
@Config
public final class TurretMechanism {
    /** Driver Station configuration name for the turret motor. */
    public static String MOTOR_NAME = "turretMotor";

    /** Reverse this if positive motor power makes turret heading decrease. */
    public static boolean MOTOR_REVERSED = false;

    /**
     * Encoder ticks for one full turret revolution (360 deg), including every external gear or
     * belt reduction between the motor shaft and the turret ring.
     *
     * <p>Example: a goBILDA 312 RPM motor is 537.7 ticks/rev; a REV HD Hex 20:1 is 560 ticks/rev.
     * Multiply by the external gear ratio. The value must be positive and finite before calibration
     * and is snapshotted once when calibrated so mid-run edits cannot shift the ±270 deg limits.
     */
    public static double TICKS_PER_TURRET_REVOLUTION = 560;

    /** Logical forward reference used for zero calibration and {@link #home()}. */
    public static final double HOME_HEADING_DEGREES = 0.0;

    /** Signed lower soft travel limit (degrees relative to forward). */
    public static final double MIN_HEADING_DEGREES = -270.0;

    /** Signed upper soft travel limit (degrees relative to forward). */
    public static final double MAX_HEADING_DEGREES = 270.0;

    /**
     * Flip between 1.0 and -1.0 if AprilTag tracking initially turns away from a target.
     * Motor direction and camera-bearing direction are calibrated independently.
     */


    // thống sô thuận toán Tự động ngắm
    public static double TRACKING_DIRECTION = -1.0;

    /** Camera optical-axis offset added to measured AprilTag bearing (degrees). */
    public static double CAMERA_BEARING_OFFSET_DEGREES = 0.0;

    /** Fraction of measured bearing error applied per vision frame to avoid overshoot. */
    public static double TRACKING_HEADING_GAIN = 0.70;

    /** Ignore small bearing jitter inside this deadband (degrees). */
    public static double BEARING_DEADBAND_DEGREES = 1.5;

    /** Maximum heading step requested from a single vision update (degrees). */
    public static double MAX_AUTO_CORRECTION_DEGREES = 20.0;

    /** Heading error considered arrived (degrees). */
    public static double HEADING_TOLERANCE_DEGREES = 1.5;

    /** Proportional gain (motor power per degree of heading error). */



    // pid
    public static double KP_POWER_PER_DEGREE = 0.00005;

    /** Very low minimum auto power outside tolerance to overcome static friction. */
    public static double MIN_AUTO_MOTOR_POWER = 0.05;

    /** Very low maximum auto-tracking motor power cap (in [0, 1]). */
    public static double MAX_AUTO_MOTOR_POWER = 0.12;

    /** Very low maximum manual motor power cap (in [0, 1]). */
    public static double MAX_MANUAL_MOTOR_POWER = 0.12;

    private final DcMotorEx motor;
    private boolean calibrated;
    private int referenceEncoderTicks;
    private double referenceHeadingDegrees;
    private double ticksPerRevolution;
    private double targetHeadingDegrees = Double.NaN;

    public TurretMechanism(HardwareMap hardwareMap) {
        this(hardwareMap, MOTOR_NAME);
    }

    public TurretMechanism(HardwareMap hardwareMap, String motorName) {
        this(hardwareMap.get(DcMotorEx.class, motorName));
    }

    TurretMechanism(DcMotorEx motor) {
        this.motor = motor;
        motor.setPower(0.0);
        motor.setDirection(MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public boolean isCalibrated() {
        return calibrated;
    }

    /** Anchors the turret's current physical position as {@value #HOME_HEADING_DEGREES} degrees. */
    public void zeroHeadingAtCurrentPosition() {
        setKnownHeadingAtCurrentPosition(HOME_HEADING_DEGREES);
    }

    /**
     * Anchors the relative encoder once at a known signed heading within
     * [{@value #MIN_HEADING_DEGREES}, {@value #MAX_HEADING_DEGREES}] degrees.
     *
     * <p>Re-applies {@link #MOTOR_REVERSED} and snapshots {@link #TICKS_PER_TURRET_REVOLUTION}
     * before reading the starting tick count. Subsequent calls are ignored so an accidental button
     * press cannot shift the cable-protection limits mid-run.
     */
    public void setKnownHeadingAtCurrentPosition(double knownHeadingDegrees) {
        double scale = TICKS_PER_TURRET_REVOLUTION;
        if (calibrated
                || !Double.isFinite(scale) || scale <= 0.0
                || !Double.isFinite(knownHeadingDegrees)
                || knownHeadingDegrees < MIN_HEADING_DEGREES
                || knownHeadingDegrees > MAX_HEADING_DEGREES) {
            return;
        }
        motor.setPower(0.0);
        motor.setDirection(MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        referenceEncoderTicks = motor.getCurrentPosition();
        referenceHeadingDegrees = knownHeadingDegrees;
        ticksPerRevolution = scale;
        targetHeadingDegrees = knownHeadingDegrees;
        calibrated = true;
    }

    /** Requests a signed heading clipped to [{@value #MIN_HEADING_DEGREES}, {@value #MAX_HEADING_DEGREES}]. */
    public void setTargetHeadingDegrees(double headingDegrees) {
        if (calibrated && Double.isFinite(headingDegrees)) {
            targetHeadingDegrees = Range.clip(
                    headingDegrees, MIN_HEADING_DEGREES, MAX_HEADING_DEGREES);
        }
    }

    /**
     * Converts a fresh AprilTag bearing (degrees, from a turret-mounted webcam) into the next
     * bounded heading target.
     *
     * @return {@code true} when calibrated and the bearing was usable
     */
    public boolean trackBearing(double bearingDegrees) {
        double current = getCurrentHeadingDegrees();
        double error = bearingDegrees + CAMERA_BEARING_OFFSET_DEGREES;
        if (!Double.isFinite(current) || !Double.isFinite(error)) {
            return false;
        }
        if (Math.abs(error) <= Math.max(0.0, BEARING_DEADBAND_DEGREES)) {
            setTargetHeadingDegrees(current);
            return true;
        }
        double maxCorrection = Math.max(0.0, MAX_AUTO_CORRECTION_DEGREES);
        double rawCorrection = TRACKING_DIRECTION * error * TRACKING_HEADING_GAIN;
        if (!Double.isFinite(rawCorrection) || !Double.isFinite(maxCorrection)) {
            return false;
        }
        double boundedCorrection = Range.clip(rawCorrection, -maxCorrection, maxCorrection);
        setTargetHeadingDegrees(current + boundedCorrection);
        return true;
    }

    /**
     * Drives the turret manually at low speed, tapering outward commands as it approaches ±270 deg
     * and refusing outward motion at or past either limit.
     *
     * <p>Also tracks the target to the current bounded heading so releasing the stick holds where
     * the driver stopped instead of resuming an earlier automatic move.
     */
    public void manualControl(double stickInput) {
        double current = getCurrentHeadingDegrees();
        if (!Double.isFinite(current) || !Double.isFinite(stickInput)) {
            stop();
            return;
        }
        setTargetHeadingDegrees(current);
        double requested = Range.clip(stickInput, -1.0, 1.0)
                * Range.clip(Math.abs(MAX_MANUAL_MOTOR_POWER), 0.0, 1.0);
        double remaining = requested >= 0.0
                ? MAX_HEADING_DEGREES - current
                : current - MIN_HEADING_DEGREES;
        double approachCap = Math.max(
                Math.abs(MIN_AUTO_MOTOR_POWER),
                Math.max(0.0, KP_POWER_PER_DEGREE) * Math.max(0.0, remaining));
        double power = Math.copySign(Math.min(Math.abs(requested), approachCap), requested);
        applyPower(current, power);
    }

    /** Unwinds to {@value #HOME_HEADING_DEGREES} degrees through the permitted signed range. */
    public void home() {
        setTargetHeadingDegrees(HOME_HEADING_DEGREES);
    }

    /** Brakes immediately and latches the current bounded heading as the hold target. */
    public void captureCurrentHeading() {
        stop();
        setTargetHeadingDegrees(getCurrentHeadingDegrees());
    }

    /** Leaves the last requested target unchanged. Call {@link #periodic()} to keep holding it. */
    public void hold() {
        // Deliberately no-op so periodic() continues toward or holds targetHeadingDegrees.
    }

    /** Runs one closed-loop encoder step toward {@link #getTargetHeadingDegrees()}. */
    public void periodic() {
        double current = getCurrentHeadingDegrees();
        double error = targetHeadingDegrees - current;
        if (!Double.isFinite(error) || Math.abs(error) <= Math.max(0.0, HEADING_TOLERANCE_DEGREES)) {
            stop();
            return;
        }
        double maxPower = Range.clip(Math.abs(MAX_AUTO_MOTOR_POWER), 0.0, 1.0);
        double minPower = Range.clip(Math.abs(MIN_AUTO_MOTOR_POWER), 0.0, maxPower);
        double magnitude = Range.clip(
                Math.abs(error) * Math.max(0.0, KP_POWER_PER_DEGREE),
                minPower,
                maxPower);
        applyPower(current, Math.copySign(magnitude, error));
    }

    private void applyPower(double currentHeading, double power) {
        if (!calibrated
                || !Double.isFinite(currentHeading)
                || !Double.isFinite(power)
                || (currentHeading >= MAX_HEADING_DEGREES && power > 0.0)
                || (currentHeading <= MIN_HEADING_DEGREES && power < 0.0)) {
            stop();
            return;
        }
        motor.setPower(power);
    }

    /** Stops the turret motor immediately (holds via {@link DcMotor.ZeroPowerBehavior#BRAKE}). */
    public void stop() {
        motor.setPower(0.0);
    }

    /** {@return actual signed heading (degrees), including any overshoot, or NaN if uncalibrated} */
    public double getCurrentHeadingDegrees() {
        if (!calibrated) {
            return Double.NaN;
        }
        double ticks = (double) motor.getCurrentPosition() - referenceEncoderTicks;
        return referenceHeadingDegrees + ticks * 360.0 / ticksPerRevolution;
    }

    /** {@return current bounded target heading (degrees), or NaN if uncalibrated} */
    public double getTargetHeadingDegrees() {
        return targetHeadingDegrees;
    }

    /** {@return target minus current heading (degrees), or NaN if uncalibrated} */
    public double getHeadingErrorDegrees() {
        return targetHeadingDegrees - getCurrentHeadingDegrees();
    }

    /** {@return last motor power command reported by the motor, in [-1, 1]} */
    public double getCommandedPower() {
        return motor.getPower();
    }

    /** {@return whether the turret is calibrated and within heading tolerance of its target} */
    public boolean isAtTarget() {
        double error = getHeadingErrorDegrees();
        return Double.isFinite(error) && Math.abs(error) <= Math.max(0.0, HEADING_TOLERANCE_DEGREES);
    }

    /** {@return whether the turret has reached or exceeded either ±270 deg soft limit} */
    public boolean isAtTravelLimit() {
        double heading = getCurrentHeadingDegrees();
        return Double.isFinite(heading)
                && (heading <= MIN_HEADING_DEGREES || heading >= MAX_HEADING_DEGREES);
    }
}
