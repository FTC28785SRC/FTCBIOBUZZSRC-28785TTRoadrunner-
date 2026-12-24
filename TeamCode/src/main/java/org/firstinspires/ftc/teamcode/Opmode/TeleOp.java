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
        // Khởi tạo MecanumDrive với vị trí ban đầu (0, 0, 0)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        telemetry.addData("Status", "Initialized. Ready for TeleOp!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {
            // Trong RoadRunner 1.0:
            // Trục X dương hướng về PHÍA TRƯỚC robot (-gamepad1.left_stick_y)
            // Trục Y dương hướng sang BÊN TRÁI robot (-gamepad1.left_stick_x)
            double xPos = -gamepad1.left_stick_y;   // Tiến (+) / Lùi (-)
            double yPos = -gamepad1.left_stick_x;   // Sang trái (+) / Sang phải (-)
            double turn = -gamepad1.right_stick_x;  // Xoay góc tại chỗ

            // Truyền gia tốc / tốc độ di chuyển đa hướng vào MecanumDrive
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(xPos, yPos),
                    turn
            ));

            // Cập nhật ước lượng vị trí Odometry
            drive.updatePoseEstimate();

            // Hiển thị tọa độ telemetry lên màn hình Driver Station
            Pose2d currentPose = drive.localizer.getPose();
            telemetry.addData("Status", "Running");
            telemetry.addData("Robot X", currentPose.position.x);
            telemetry.addData("Robot Y", currentPose.position.y);
            telemetry.addData("Heading (deg)", Math.toDegrees(currentPose.heading.toDouble()));
            telemetry.update();
        }
    }
}
