package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Profiles;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.DriveType;
import com.acmerobotics.roadrunner.ftc.DriveView;
import com.acmerobotics.roadrunner.ftc.DriveViewFactory;
import com.acmerobotics.roadrunner.ftc.EncoderGroup;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RollingThreeMedian;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.TankDrive;

public final class ManualFeedforwardTuner extends LinearOpMode {
    public static double DISTANCE = 64.0;

    private final DriveViewFactory factory;
    private static final PoseVelocity2d STOP = new PoseVelocity2d(new Vector2d(0, 0), 0);

    public ManualFeedforwardTuner(DriveViewFactory factory) {
        this.factory = factory;
    }

    private static String applyFit(AccelerationFit fit, boolean mecanum) {
        String reason = fit.rejection();
        if (reason != null) return reason;

        double kA = fit.estimate();
        if (mecanum) {
            MecanumDrive.PARAMS.kA = kA;
        } else {
            TankDrive.PARAMS.kA = kA;
        }
        return "public double kA = " + kA + ";";
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        DriveView view = factory.make(hardwareMap);
        TimeProfile profile = new TimeProfile(Profiles.constantProfile(DISTANCE, 0,
                view.getMaxVel(), view.getMinAccel(), view.getMaxAccel()).baseProfile);
        boolean mecanum = view.getType() == DriveType.MECANUM;
        int count = view.getForwardEncs().size();
        int[] lastPositions = new int[count];
        RollingThreeMedian[] filters = new RollingThreeMedian[count];
        for (int i = 0; i < count; i++) filters[i] = new RollingThreeMedian();

        telemetry.addLine("START: chạy profile | A: tự đo kA | Y: lái tay / hủy | B: chạy profile");
        telemetry.addData("Quãng đường mỗi chiều (inch)", DISTANCE);
        telemetry.update();
        waitForStart();

        boolean driver = false, forwards = true, lastA = false;
        double legStart = System.nanoTime() * 1e-9;
        double lastTime = Double.NaN, previousVelocity = Double.NaN, appliedVolts = Double.NaN;
        AccelerationFit fit = null;
        String result = "";
        try {
            while (opModeIsActive()) {
                boolean a = gamepad1.a;
                boolean startFit = a && !lastA;
                lastA = a;
                for (EncoderGroup group : view.getEncoderGroups()) group.bulkRead();
                double now = System.nanoTime() * 1e-9;
                double dt = now - lastTime;
                double velocity = 0;
                for (int i = 0; i < count; i++) {
                    PositionVelocityPair pv = view.encoder(view.getForwardEncs().get(i)).getPositionAndVelocity();
                    double ticksPerSecond = pv.velocity != null ? pv.velocity.doubleValue()
                            : dt > 0 ? filters[i].update((pv.position - lastPositions[i]) / dt) : Double.NaN;
                    lastPositions[i] = pv.position;
                    velocity += ticksPerSecond;
                    telemetry.addData("v" + i, ticksPerSecond * view.getInPerTick());
                }
                velocity /= count;

                if (gamepad1.y) {
                    if (fit != null) result = "Đã hủy đo kA.";
                    driver = true;
                    fit = null;
                } else if (startFit || (driver && gamepad1.b)) {
                    driver = false;
                    forwards = true;
                    legStart = now;
                    appliedVolts = Double.NaN;
                    if (startFit) {
                        fit = new AccelerationFit(mecanum ? MecanumDrive.PARAMS.kS : TankDrive.PARAMS.kS,
                                mecanum ? MecanumDrive.PARAMS.kV : TankDrive.PARAMS.kV, view.getInPerTick());
                        result = "";
                    }
                }

                if (driver) {
                    view.setDrivePowers(new PoseVelocity2d(new Vector2d(-gamepad1.left_stick_y,
                            mecanum ? -gamepad1.left_stick_x : 0), -gamepad1.right_stick_x));
                } else {
                    if (fit != null) fit.add(dt, previousVelocity, velocity, appliedVolts, forwards);
                    if (now - legStart >= profile.duration) {
                        if (fit != null) {
                            fit.resetWindow();
                            if (!forwards) {
                                result = applyFit(fit, mecanum);
                                fit = null;
                            }
                        }
                        forwards = !forwards;
                        legStart = now;
                    }

                    DualNum<Time> target = profile.get(now - legStart).drop(1);
                    if (!forwards) target = target.unaryMinus();
                    telemetry.addData("vref", target.get(0));
                    double battery = view.getVoltageSensor().getVoltage();
                    double power = view.getFeedforwardFactory().make().compute(target) / battery;
                    if (!(battery > 0 && Double.isFinite(battery) && Double.isFinite(power))) {
                        view.setDrivePowers(STOP);
                        telemetry.addLine("Điện áp hoặc feedforward không hợp lệ. Đã dừng.");
                        telemetry.update();
                        break;
                    }
                    double clippedPower = Math.max(-1, Math.min(1, power));
                    view.setDrivePowers(new PoseVelocity2d(new Vector2d(clippedPower, 0), 0));
                    appliedVolts = Math.abs(power) < 1 ? clippedPower * battery : Double.NaN;
                }
                telemetry.addData("mode", driver ? "DRIVER_MODE" : "TUNING_MODE");
                telemetry.addLine("A: tự đo kA | Y: lái tay / hủy | B: chạy profile");
                if (fit != null) telemetry.addData("Tự đo kA", forwards ? "Đang chạy tiến" : "Đang chạy lùi");
                if (!result.isEmpty()) telemetry.addData("Kết quả", result);
                telemetry.update();
                lastTime = now;
                previousVelocity = velocity;
            }
        } finally {
            view.setDrivePowers(STOP);
        }
    }
}
