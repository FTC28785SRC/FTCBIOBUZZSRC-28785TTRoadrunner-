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
            // - left_stick_x: Sang trái / Sang phải (Strafe)
            double axial   = -gamepad1.left_stick_y;
            double lateral =  gamepad1.left_stick_x;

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
            PoseVelocity2d powers = new PoseVelocity2d(
                    new Vector2d(axial, lateral),
                    yaw
            );
            drive.setDrivePowers(powers);

            // Tính toán công suất từng bánh theo mô hình Mecanum Kinematics để hiển thị trực quan lên telemetry
            // Giúp kiểm tra trực tiếp motor nào đang hoạt động và xác định chính xác cổng cắm motor:
            double r = Math.hypot(lateral, axial);
            double robotAngle = Math.atan2(axial, lateral) - Math.PI / 4;

            double lf = r * Math.cos(robotAngle) + yaw;
            double rf = r * Math.sin(robotAngle) - yaw;
            double lb = r * Math.sin(robotAngle) + yaw;
            double rb = r * Math.cos(robotAngle) - yaw;

            // Chuẩn hóa công suất nếu vượt quá 1.0
            double max = Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                                  Math.max(Math.abs(lb), Math.abs(rb)));
            if (max > 1.0) {
                lf /= max;
                rf /= max;
                lb /= max;
                rb /= max;
            }

            // Hiển thị trạng thái hoạt động của từng bánh lên Driver Station để hỗ trợ cắm đúng motor
            telemetry.addData("=== KIEM TRA CONG CAM MOTOR ===", "");
            telemetry.addData("1. Banh Trai Truoc (leftFront)", "%.2f", lf);
            telemetry.addData("2. Banh Trai Sau  (leftBack)",  "%.2f", lb);
            telemetry.addData("3. Banh Phai Truoc(rightFront)", "%.2f", rf);
            telemetry.addData("4. Banh Phai Sau  (rightBack)", "%.2f", rb);
            telemetry.addData("--------------------------------", "");
            telemetry.addData("Dieu khien xoay:", "Right Stick X hoac giu L1 (Trai) / R1 (Phai)");
            telemetry.update();
        }
    }
}
