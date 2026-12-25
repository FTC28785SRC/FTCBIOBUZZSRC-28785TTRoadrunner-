package org.firstinspires.ftc.teamcode.Opmode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "MecanumTeleOp", group = "TeleOp")
public class TeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Khởi tạo MecanumDrive (Sử dụng cấu hình động cơ và IMU có sẵn trong MecanumDrive, không cần odometry)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        telemetry.addData(">>", "Da khoi tao xong. Nhan START de bat dau!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {
            // Lấy giá trị từ tay cầm (Gamepad 1) cho chuyển động đa hướng Mecanum:
            // - left_stick_y: Tiến / Lùi (đảo dấu vì gạt lên là -1)
            // - left_stick_x: Trái / Phải (đảo dấu vì trong RoadRunner +y là sang trái)
            double axial   = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;

            // Xoay robot: Kết hợp giữa cần phải (right_stick_x) VÀ nút R1 / L1
            // - R1: Xoay sang phải
            // - L1: Xoay sang trái
            double yaw = -gamepad1.right_stick_x;
            if (gamepad1.right_bumper) {
                yaw = -1.0; // Xoay phải khi giữ R1
            } else if (gamepad1.left_bumper) {
                yaw = 1.0;  // Xoay trái khi giữ L1
            }

            // Gửi lệnh di chuyển đa hướng tới MecanumDrive
            // (MecanumDrive.setDrivePowers tự động áp dụng PARAMS.drivePowerScale = 0.8)
            PoseVelocity2d powers = new PoseVelocity2d(
                    new Vector2d(axial, lateral),
                    yaw
            );
            drive.setDrivePowers(powers);

            // Hiển thị công suất thực tế đã gửi tới từng motor từ MecanumDrive
            double scale = Math.max(0.0, Math.min(1.0, MecanumDrive.PARAMS.drivePowerScale));
            telemetry.addData("=== KIEM TRA CONG CAM MOTOR ===", "");
            telemetry.addData("Gioi han toc do (MecanumDrive)", "%.0f%%", scale * 100);
            telemetry.addData("1. Banh Trai Truoc (leftFront)", "%.2f", drive.leftFront.getPower());
            telemetry.addData("2. Banh Trai Sau  (leftBack)",  "%.2f", drive.leftBack.getPower());
            telemetry.addData("3. Banh Phai Truoc(rightFront)", "%.2f", drive.rightFront.getPower());
            telemetry.addData("4. Banh Phai Sau  (rightBack)", "%.2f", drive.rightBack.getPower());
            telemetry.addData("--------------------------------", "");
            telemetry.addData("Dieu khien xoay:", "Right Stick X hoac giu L1 (Trai) / R1 (Phai)");
            telemetry.update();
        }
    }
}
