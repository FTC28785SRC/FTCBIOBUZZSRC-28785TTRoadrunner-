package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Encoder-controlled, full-rotation turret controller.
 *
 * <p>The configured {@link DcMotorEx} must be named {@value #MOTOR_NAME} and have a working
 * encoder. This class treats 0 degrees and 360 degrees as the same heading and selects the
 * shortest encoder path to each requested heading.
 *
 * <p><b>Mechanical safety:</b> only use the continuous 360-degree behavior when the turret is
 * physically designed for it, such as with a slip ring or managed cable path. An ordinary wire
 * bundle can twist and fail if the turret makes multiple revolutions.
 *
 * <p>The motor encoder is relative, not absolute. Before tracking, place the turret at its known
 * forward reference and call {@link #zeroHeadingAtCurrentPosition()} (the OpMode maps this to Y).
 * {@link #TICKS_PER_TURRET_REVOLUTION} must include the motor encoder counts and all gearing
 * between the motor and the turret.
 */
@Config
public final class TurretMechanism {
    /** Driver Station configuration name for the turret motor. */
    public static String MOTOR_NAME = "turretMotor";

    /** Reverse this if positive motor power makes heading decrease. */
    public static boolean MOTOR_REVERSED = false;

    /**
     * Encoder ticks for one complete turret revolution, including every external reduction stage.
     * A goBILDA 312 RPM motor alone is 537.7 ticks/rev; multiply that by the turret gear ratio.
     */
    public static double TICKS_PER_TURRET_REVOLUTION = 537.7;

    /** Logical forward reference used by {@link #home()} and zero calibration. */
    public static double HOME_HEADING_DEGREES = 0.0;

    /**
     * Flip between 1.0 and -1.0 if AprilTag tracking initially turns away from a target.
     * Motor direction and camera-bearing direction are independent calibrations.
     */
    public static double TRACKING_DIRECTION = 1.0;

    /** Camera optical-axis trim added to the AprilTag bearing before correction. */
    public static double CAMERA_BEARING_OFFSET_DEGREES = 0.0;

    /** Fraction of the measured bearing error requested as the next heading correction. */
    public static double TRACKING_HEADING_GAIN = 0.70;

    /** Ignore small bearing changes so vision noise does not make the motor chatter. */
    public static double BEARING_DEADBAND_DEGREES = 1.5;

    /** Caps one vision update's requested heading correction for gentler target acquisition. */
    public static double MAX_AUTO_CORRECTION_DEGREES = 30.0;

    /** Heading error treated as arrived. */
    public static double HEADING_TOLERANCE_DEGREES = 1.5;

    /** Motor power per degree of heading error for the software position controller. */
    public static double KP_POWER_PER_DEGREE = 0.009;

    /** Minimum auto power used outside the tolerance to overcome static friction. */
    public static double MIN_AUTO_MOTOR_POWER = 0.06;

    /** Conservative auto-tracking power cap to reduce motor and gearbox load. */
    public static double MAX_AUTO_MOTOR_POWER = 0.25;

    /** Conservative direct-power cap used while the driver holds the manual stick. */
    public static double MAX_MANUAL_MOTOR_POWER = 0.20;

    private final DcMotorEx motor;
    private double zeroEncoderTicks;
    private double targetHeadingUnwrappedDegrees;

    /**
     * Resolves the motor with {@link #MOTOR_NAME}. The current physical position is initially
     * considered {@link #HOME_HEADING_DEGREES}; use {@link #zeroHeadingAtCurrentPosition()} after
     * positioning the turret at its actual forward reference.
     */
    public TurretMechanism(HardwareMap hardwareMap) {
        this(hardwareMap, MOTOR_NAME);
    }

    /**
     * Resolves a motor by name and configures encoder feedback with braking at zero power.
     *
     * @param hardwareMap the OpMode hardware map
     * @param motorName Driver Station name of the encoder-equipped turret motor
     */
    public TurretMechanism(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0.0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        zeroEncoderTicks = motor.getCurrentPosition() - ticksForDegrees(HOME_HEADING_DEGREES);
        targetHeadingUnwrappedDegrees = HOME_HEADING_DEGREES;
    }

    /**
     * Defines the turret's current physical position as {@link #HOME_HEADING_DEGREES}.
     *
     * <p>This changes only the software reference; it does not move or reset the motor.
     */
    public void zeroHeadingAtCurrentPosition() {
        setKnownHeadingAtCurrentPosition(HOME_HEADING_DEGREES);
    }

    /**
     * Defines the turret's current physical position as a known field-relative heading.
     *
     * <p>This changes only the software reference; it does not move or reset the motor.
     */
    public void setKnownHeadingAtCurrentPosition(double knownHeadingDegrees) {
        if (!Double.isFinite(knownHeadingDegrees)) {
            return;
        }
        double wrappedHeading = wrapDegrees(knownHeadingDegrees);
        zeroEncoderTicks = motor.getCurrentPosition() - ticksForDegrees(wrappedHeading);
        targetHeadingUnwrappedDegrees = wrappedHeading;
        motor.setPower(0.0);
    }

    /**
     * Requests a heading in the full [0, 360) degree range. The nearest equivalent encoder
     * position is chosen so moving from 359 degrees to 0 degrees travels 1 degree, not 359.
     */
    public void setTargetHeadingDegrees(double headingDegrees) {
        if (!Double.isFinite(headingDegrees)) {
            return;
        }
        targetHeadingUnwrappedDegrees = nearestEquivalentHeading(
                wrapDegrees(headingDegrees), getCurrentHeadingUnwrappedDegrees());
    }

    /**
     * Converts a camera-relative AprilTag bearing into the next full-rotation target heading.
     *
     * <p>The bearing is normally {@code AprilTagDetection.ftcPose.bearing}, in degrees. This
     * assumes the camera turns with the turret; a chassis-mounted camera needs a separate
     * robot-pose-to-turret-heading calculation.
     *
     * @return {@code true} when the bearing was usable
     */
    public boolean trackBearing(double bearingDegrees) {
        if (!Double.isFinite(bearingDegrees)) {
            return false;
        }

        double bearingError = bearingDegrees + CAMERA_BEARING_OFFSET_DEGREES;
        double currentHeading = getCurrentHeadingUnwrappedDegrees();
        if (Math.abs(bearingError) <= Math.max(0.0, BEARING_DEADBAND_DEGREES)) {
            targetHeadingUnwrappedDegrees = currentHeading;
            return true;
        }

        double correction = TRACKING_DIRECTION * bearingError * TRACKING_HEADING_GAIN;
        double maximumCorrection = Math.max(0.0, MAX_AUTO_CORRECTION_DEGREES);
        correction = Range.clip(correction, -maximumCorrection, maximumCorrection);
        targetHeadingUnwrappedDegrees = currentHeading + correction;
        return true;
    }

    /**
     * Direct manual motor control. Call this every loop while a stick is held; it keeps the
     * automatic target at the current heading so releasing the stick does not resume an old move.
     */
    public void manualControl(double stickInput) {
        targetHeadingUnwrappedDegrees = getCurrentHeadingUnwrappedDegrees();
        double power = Range.clip(stickInput, -1.0, 1.0)
                * Range.clip(Math.abs(MAX_MANUAL_MOTOR_POWER), 0.0, 1.0);
        motor.setPower(power);
    }

    /** Commands the calibrated home heading using the shortest wrapped path. */
    public void home() {
        setTargetHeadingDegrees(HOME_HEADING_DEGREES);
    }

    /**
     * Keeps the current automatic target. Call {@link #periodic()} after this so the motor can
     * brake at the last requested heading while the camera has no valid target.
     */
    public void hold() {
        // The target deliberately remains unchanged.
    }

    /**
     * Runs one auto-heading control step. Call once per OpMode loop whenever manual control is not
     * active.
     */
    public void periodic() {
        double headingError = targetHeadingUnwrappedDegrees - getCurrentHeadingUnwrappedDegrees();
        double tolerance = Math.max(0.0, HEADING_TOLERANCE_DEGREES);
        if (Math.abs(headingError) <= tolerance) {
            motor.setPower(0.0);
            return;
        }

        double maximumPower = Range.clip(Math.abs(MAX_AUTO_MOTOR_POWER), 0.0, 1.0);
        double minimumPower = Range.clip(Math.abs(MIN_AUTO_MOTOR_POWER), 0.0, maximumPower);
        double requestedPower = Range.clip(
                headingError * Math.max(0.0, KP_POWER_PER_DEGREE),
                -maximumPower,
                maximumPower
        );
        if (Math.abs(requestedPower) < minimumPower) {
            requestedPower = Math.copySign(minimumPower, headingError);
        }
        motor.setPower(requestedPower);
    }

    /** Stops the turret motor immediately. */
    public void stop() {
        motor.setPower(0.0);
    }

    /** {@return current heading normalized to [0, 360) degrees} */
    public double getCurrentHeadingDegrees() {
        return wrapDegrees(getCurrentHeadingUnwrappedDegrees());
    }

    /** {@return current encoder-derived heading without wrapping, useful for diagnostics} */
    public double getCurrentHeadingUnwrappedDegrees() {
        return degreesForTicks(motor.getCurrentPosition() - zeroEncoderTicks);
    }

    /** {@return target heading normalized to [0, 360) degrees} */
    public double getTargetHeadingDegrees() {
        return wrapDegrees(targetHeadingUnwrappedDegrees);
    }

    /** {@return current closed-loop heading error, in degrees} */
    public double getHeadingErrorDegrees() {
        return targetHeadingUnwrappedDegrees - getCurrentHeadingUnwrappedDegrees();
    }

    /** {@return the last power command reported by the motor, in [-1, 1]} */
    public double getCommandedPower() {
        return motor.getPower();
    }

    /** {@return whether the encoder heading is inside the configured target tolerance} */
    public boolean isAtTarget() {
        return Math.abs(getHeadingErrorDegrees()) <= Math.max(0.0, HEADING_TOLERANCE_DEGREES);
    }

    private static double ticksForDegrees(double degrees) {
        return degrees * safeTicksPerRevolution() / 360.0;
    }

    private static double degreesForTicks(double ticks) {
        return ticks * 360.0 / safeTicksPerRevolution();
    }

    private static double safeTicksPerRevolution() {
        return Math.max(1.0, Math.abs(TICKS_PER_TURRET_REVOLUTION));
    }

    private static double nearestEquivalentHeading(
            double wrappedTargetDegrees,
            double referenceUnwrappedDegrees
    ) {
        return referenceUnwrappedDegrees + signedAngleDifference(
                wrappedTargetDegrees,
                wrapDegrees(referenceUnwrappedDegrees)
        );
    }

    private static double signedAngleDifference(double targetDegrees, double currentDegrees) {
        double difference = wrapDegrees(targetDegrees - currentDegrees);
        return difference >= 180.0 ? difference - 360.0 : difference;
    }

    private static double wrapDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        return wrapped < 0.0 ? wrapped + 360.0 : wrapped;
    }
}
