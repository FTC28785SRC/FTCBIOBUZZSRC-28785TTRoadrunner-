package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

// Camera C270 gắn TRÊN turret. Motor turret có encoder, tên cấu hình "turretMotor".
@TeleOp(name = "AprilTag Auto Align L", group = "Vision")
public class AprailTagAutoelignL extends OpMode {
    private final AprailTagWebcam webcam = new AprailTagWebcam();
    private MecanumDrive drive;
    private TurretMechanism turret;

    private String alliance = "BLUE";
    private boolean wasActive = false;
    private boolean autoAim = true;     // mặc định luôn tự ngắm
    private boolean previousA = false;

    @Override
    public void init() {
        webcam.init(hardwareMap, telemetry);
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        turret = new TurretMechanism(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) alliance = "BLUE";
        if (gamepad1.b) alliance = "RED";
        telemetry.addData("Liên minh (X = BLUE, B = RED)", alliance);
        telemetry.addLine("Xoay turret thẳng về trước, sau START bấm Y");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Lái xe bằng tay như bình thường
        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                -gamepad1.right_stick_x));

        // null = chưa có khung hình mới
        List<AprilTagDetection> fresh = webcam.getAprilTagProcessor().getFreshDetections();

        if (gamepad1.y && !turret.isCalibrated()) turret.zeroHeadingAtCurrentPosition();

        if (!turret.isCalibrated()) {
            telemetry.addLine("Turret đang khóa: đặt thẳng về trước rồi bấm Y");
        } else {
            boolean a = gamepad1.a;
            if (a && !previousA) autoAim = !autoAim;
            previousA = a;
            double manual = gamepad1.dpad_left ? 0.8 : gamepad1.dpad_right ? -0.8 : 0;

            if (manual != 0) {
                turret.manualControl(manual);
                wasActive = true;
            } else {
                if (gamepad1.x) {
                    turret.home();
                    autoAim = false;   // bấm A để ngắm lại
                    wasActive = false;
                } else if (autoAim) {
                    AprilTagDetection target = fresh == null ? null : findTarget(fresh);
                    if (target != null) {
                        turret.trackBearing(target.ftcPose.bearing);
                        webcam.displayDetectionTelemetry(target);
                    }
                    wasActive = true;
                } else if (wasActive) {
                    turret.captureCurrentHeading(); // tắt tự ngắm thì đứng tại chỗ
                    wasActive = false;
                }
                turret.periodic();
            }

            telemetry.addData("Tự ngắm (A)", autoAim ? "BẬT" : "TẮT");
            telemetry.addData("Heading", turret.getCurrentHeadingDegrees());
            telemetry.addData("Target", turret.getTargetHeadingDegrees());
            if (turret.getFault() != null) telemetry.addData("LỖI TURRET", turret.getFault());
        }
        telemetry.update();
    }

    // Tag đơn: nhận hết. Cluster: chỉ phe mình và đang ngửa. Chọn cái gần tâm ảnh nhất.
    private AprilTagDetection findTarget(List<AprilTagDetection> detections) {
        AprilTagDetection best = null;
        for (AprilTagDetection d : detections) {
            if (d.ftcPose == null) continue;
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                if (!c.metadata.name.toUpperCase().startsWith(alliance)
                        || Math.abs(d.ftcPose.roll) >= 90) continue;
            }
            if (best == null || Math.abs(d.ftcPose.bearing) < Math.abs(best.ftcPose.bearing)) {
                best = d;
            }
        }
        return best;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        webcam.stop();
    }
}
