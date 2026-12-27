package org.firstinspires.ftc.teamcode.tuning;

/** Fits V - kS sign(v) - kV v = kA a, with velocity in encoder ticks/s. */
final class AccelerationFit {
    private final double kS, kV, inPerTick;
    private final DirectionFit forward = new DirectionFit();
    private final DirectionFit reverse = new DirectionFit();
    private double elapsed, deltaVelocity, residualIntegral;

    private static final class DirectionFit {
        int windows;
        double cross, squares;

        double estimate() {
            return cross / squares;
        }
    }

    AccelerationFit(double kS, double kV, double inPerTick) {
        this.kS = kS;
        this.kV = kV;
        this.inPerTick = inPerTick;
    }

    void resetWindow() {
        elapsed = deltaVelocity = residualIntegral = 0;
    }

    // Voltage belongs to the motor command held between the two encoder readings.
    void add(double dt, double v0, double v1, double volts, boolean forwards) {
        int sign = forwards ? 1 : -1;
        if (!(dt > 0 && dt <= 0.1 && sign * v0 * inPerTick > 1
                && sign * v1 * inPerTick > 1 && Double.isFinite(volts)
                && Double.isFinite(v0) && Double.isFinite(v1))) {
            resetWindow();
            return;
        }

        elapsed += dt;
        deltaVelocity += v1 - v0;
        residualIntegral += (volts - sign * kS - kV * (v0 + v1) / 2) * dt;
        if (elapsed >= 0.12) {
            // Use changes over a window so encoder quantization at cruise has little influence.
            if (Math.abs(deltaVelocity) * inPerTick >= 1.0) {
                DirectionFit fit = forwards ? forward : reverse;
                fit.cross += deltaVelocity * residualIntegral;
                fit.squares += deltaVelocity * deltaVelocity;
                fit.windows++;
            }
            resetWindow();
        }
    }

    String rejection() {
        if (forward.windows < 2 || reverse.windows < 2) {
            return "Thiếu dữ liệu gia tốc (tiến/lùi: " + forward.windows + "/" + reverse.windows + ")";
        }
        double f = forward.estimate(), r = reverse.estimate();
        if (!Double.isFinite(f) || !Double.isFinite(r) || f < 0 || r < 0) {
            return "kA âm hoặc không hợp lệ. Kiểm tra kS, kV và encoder.";
        }
        if (Math.abs(f - r) > 0.30 * ((f + r) / 2)) {
            return "kA tiến và lùi lệch quá 30%.";
        }
        return null;
    }

    double estimate() {
        return (forward.cross + reverse.cross) / (forward.squares + reverse.squares);
    }
}
