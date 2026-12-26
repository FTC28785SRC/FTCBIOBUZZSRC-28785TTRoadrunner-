package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/** Turret có giới hạn ±270 độ. Quy ước: heading dương = ngược chiều kim đồng hồ (nhìn từ trên). */
@Config
public final class TurretMechanism {
    public static String MOTOR_NAME = "turretMotor";
    /** Đổi nếu đẩy stick sang PHẢI mà turret quay sang TRÁI. */
    public static boolean MOTOR_REVERSED = false;
    /** Đổi thành -1 nếu turret quay theo chiều kim đồng hồ mà heading lại TĂNG. */
    public static double ENCODER_SIGN = 1.0;
    /** Số tick cho 1 vòng TURRET = tick của motor x tỉ số truyền ngoài. PHẢI đo lại. */
    public static double TICKS_PER_TURRET_REVOLUTION = 560;

    public static final double HOME_HEADING_DEGREES = 0.0;
    public static final double MIN_HEADING_DEGREES = -270.0;
    public static final double MAX_HEADING_DEGREES = 270.0;

    public static double TRACKING_DIRECTION = 1.0;
    public static double CAMERA_BEARING_OFFSET_DEGREES = 0.0;
    public static double TRACKING_HEADING_GAIN = 0.50;
    public static double BEARING_DEADBAND_DEGREES = 1.5;
    public static double MAX_AUTO_CORRECTION_DEGREES = 15.0;
    public static double HEADING_TOLERANCE_DEGREES = 1.5;

    public static double KP_POWER_PER_DEGREE = 0.006;
    public static double MIN_AUTO_MOTOR_POWER = 0.08;
    public static double MAX_AUTO_MOTOR_POWER = 0.20;
    public static double MAX_MANUAL_MOTOR_POWER = 0.20;

    private final DcMotorEx motor;
    private boolean calibrated;
    private int referenceEncoderTicks;
    private double referenceHeadingDegrees;
    private double ticksPerRevolution;
    private double encoderSign;
    private double targetHeadingDegrees = Double.NaN;

    // Bảo vệ chống quay mất kiểm soát
    private String fault;
    private double guardDirection, guardHeading;
    private long guardTime;

    public TurretMechanism(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotorEx.class, MOTOR_NAME));
    }

    TurretMechanism(DcMotorEx motor) {
        this.motor = motor;
        motor.setPower(0.0);
        applyDirection();
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Không dùng RUN_USING_ENCODER: nếu dây motor/encoder ngược nhau, motor sẽ chạy hết tốc lực.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void applyDirection() {
        motor.setDirection(MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
    }

    public boolean isCalibrated() {
        return calibrated;
    }

    /** Trả về null nếu không có lỗi. Lỗi được giữ đến khi chạy lại OpMode. */
    public String getFault() {
        return fault;
    }

    public void zeroHeadingAtCurrentPosition() {
        double scale = TICKS_PER_TURRET_REVOLUTION;
        if (calibrated || !(scale > 0.0)) {
            return;
        }
        motor.setPower(0.0);
        applyDirection();
        referenceEncoderTicks = motor.getCurrentPosition();
        referenceHeadingDegrees = HOME_HEADING_DEGREES;
        ticksPerRevolution = scale;
        encoderSign = ENCODER_SIGN < 0 ? -1.0 : 1.0;
        targetHeadingDegrees = HOME_HEADING_DEGREES;
        calibrated = true;
    }

    public void setTargetHeadingDegrees(double headingDegrees) {
        if (calibrated && Double.isFinite(headingDegrees)) {
            targetHeadingDegrees = Range.clip(
                    headingDegrees, MIN_HEADING_DEGREES, MAX_HEADING_DEGREES);
        }
    }

    public boolean trackBearing(double bearingDegrees) {
        double current = getCurrentHeadingDegrees();
        double error = bearingDegrees + CAMERA_BEARING_OFFSET_DEGREES;
        if (!Double.isFinite(current) || !Double.isFinite(error)) {
            return false;
        }
        if (Math.abs(error) <= BEARING_DEADBAND_DEGREES) {
            setTargetHeadingDegrees(current);
            return true;
        }
        double correction = Range.clip(TRACKING_DIRECTION * error * TRACKING_HEADING_GAIN,
                -MAX_AUTO_CORRECTION_DEGREES, MAX_AUTO_CORRECTION_DEGREES);
        setTargetHeadingDegrees(current + correction);
        return true;
    }

    public void manualControl(double stickInput) {
        double current = getCurrentHeadingDegrees();
        if (!Double.isFinite(current)) {
            stop();
            return;
        }
        setTargetHeadingDegrees(current);
        applyPower(current, Range.clip(stickInput, -1.0, 1.0) * MAX_MANUAL_MOTOR_POWER);
    }

    public void home() {
        setTargetHeadingDegrees(HOME_HEADING_DEGREES);
    }

    public void captureCurrentHeading() {
        stop();
        setTargetHeadingDegrees(getCurrentHeadingDegrees());
    }

    public void hold() {
        // periodic() tiếp tục giữ mục tiêu hiện tại
    }

    public void periodic() {
        double current = getCurrentHeadingDegrees();
        double error = targetHeadingDegrees - current;
        if (!Double.isFinite(error) || Math.abs(error) <= HEADING_TOLERANCE_DEGREES) {
            stop();
            return;
        }
        double magnitude = Range.clip(Math.abs(error) * KP_POWER_PER_DEGREE,
                MIN_AUTO_MOTOR_POWER, MAX_AUTO_MOTOR_POWER);
        applyPower(current, Math.copySign(magnitude, error));
    }

    private void applyPower(double current, double power) {
        if (fault != null || !calibrated
                || (current >= MAX_HEADING_DEGREES && power > 0.0)
                || (current <= MIN_HEADING_DEGREES && power < 0.0)) {
            stop();
            return;
        }
        if (Math.abs(power) < MIN_AUTO_MOTOR_POWER) {
            guardDirection = 0; // công suất quá nhỏ, không kiểm tra kẹt
        } else {
            double direction = Math.signum(power);
            long now = System.nanoTime();
            if (direction != guardDirection) {
                guardDirection = direction;
                guardHeading = current;
                guardTime = now;
            } else {
                double moved = (current - guardHeading) * direction;
                if (moved < -8.0) {
                    fault = "Encoder đếm ngược chiều: đổi ENCODER_SIGN";
                } else if (now - guardTime > 700_000_000L) {
                    if (moved < 1.0) {
                        fault = "Encoder không đổi: kiểm tra dây encoder, kẹt cơ khí, hoặc tăng MIN power";
                    }
                    guardHeading = current;
                    guardTime = now;
                }
            }
            if (fault != null) {
                stop();
                return;
            }
        }
        motor.setPower(power);
    }

    public void stop() {
        motor.setPower(0.0);
        guardDirection = 0;
    }

    public double getCurrentHeadingDegrees() {
        if (!calibrated) {
            return Double.NaN;
        }
        double ticks = (double) motor.getCurrentPosition() - referenceEncoderTicks;
        return referenceHeadingDegrees + encoderSign * ticks * 360.0 / ticksPerRevolution;
    }

    public double getTargetHeadingDegrees() {
        return targetHeadingDegrees;
    }

    public double getHeadingErrorDegrees() {
        return targetHeadingDegrees - getCurrentHeadingDegrees();
    }

    public double getCommandedPower() {
        return motor.getPower();
    }

    public boolean isAtTarget() {
        return Math.abs(getHeadingErrorDegrees()) <= HEADING_TOLERANCE_DEGREES;
    }

    public boolean isAtTravelLimit() {
        double heading = getCurrentHeadingDegrees();
        return heading <= MIN_HEADING_DEGREES || heading >= MAX_HEADING_DEGREES;
    }
}
