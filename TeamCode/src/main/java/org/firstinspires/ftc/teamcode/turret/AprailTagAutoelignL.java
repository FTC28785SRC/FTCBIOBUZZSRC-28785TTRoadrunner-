package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "AprilTag Auto Align L", group = "Vision")
public class AprailTagAutoelignL extends OpMode {
    // Khởi tạo đối tượng camera AprilTag tự chế
    private AprailTagWebcam aprilTagWebcam = new AprailTagWebcam();
    // Khởi tạo đối tượng điều khiển khung gầm MecanumDrive của RoadRunner
    private MecanumDrive drive;

    // --- Các thông số tinh chỉnh bộ điều khiển PD (Proportional - Derivative) ---
    public static double kP = 0.002;        // Hệ số tỉ lệ (P): Càng lớn robot quay về mục tiêu càng nhanh
    public static double kD = 0.0001;      // Hệ số đạo hàm (D): Giúp hãm phanh mượt mà, chống rung lắc/văng quá đà
    public static double angleTolerance = 0.4; // Ngưỡng sai số (độ): Nếu lệch trong khoảng này thì coi như đã ngắm chuẩn
    public static double goalX = 0;        // Vị trí mục tiêu mong muốn trên trục ngang (offset)

    // Các biến lưu trữ trạng thái phục vụ tính toán PD
    private double error = 0;       // Sai số góc hiện tại (giữa mục tiêu và camera)
    private double lastError = 0;   // Sai số ở vòng lặp trước (dùng cho phần D)
    private double curTime = 0;     // Thời điểm hiện tại
    private double lastTime = 0;    // Thời điểm ở vòng lặp trước (dùng tính Delta T)

    // Biến lưu trữ giá trị công suất lệnh điều khiển di chuyển
    private double forward, strafe, rotate;

    @Override
    public void init() {
        // Khởi tạo camera AprilTag và truyền vào hardwareMap, telemetry
        aprilTagWebcam.init(hardwareMap, telemetry);
        // Khởi tạo MecanumDrive tại vị trí khởi điểm (0,0,0)
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        telemetry.addLine("Đã khởi tạo xong hệ thống!");
        telemetry.update();
    }

    @Override
    public void start() {
        // Đặt lại đồng hồ thời gian khi bấm nút START trên Driver Station
        resetRuntime();
        curTime = getRuntime();
        lastTime = curTime;
    }

    @Override
    public void loop() {
        // Cập nhật danh sách các thẻ AprilTag nhìn thấy từ camera ở mỗi khung hình
        aprilTagWebcam.update();

        // Lấy tín hiệu điều khiển di chuyển cơ bản từ cần gạt trái (Left Stick) của tay cầm 1
        forward = -gamepad1.left_stick_y; // Tiến / lùi
        strafe = gamepad1.left_stick_x;   // Trượt ngang trái / phải
        rotate = 0;                       // Mặc định ban đầu chưa cho xoay

        // Kiểm tra nếu người chơi giữ Left Trigger > 0.3 thì kích hoạt chế độ Tự động ngắm (Auto Align)
        if (gamepad1.left_trigger > 0.3) {
            // Ưu tiên tìm thẻ AprilTag có ID số 20
            AprilTagDetection tag = aprilTagWebcam.getTagBySpecificId(20);
            if (tag == null) {
                // Nếu không thấy ID 20, lấy tạm thẻ AprilTag đầu tiên nhìn thấy trong danh sách
                if (!aprilTagWebcam.getDetectedTags().isEmpty()) {
                    tag = aprilTagWebcam.getDetectedTags().get(0);
                }
            }

            // Nếu tìm thấy thẻ và dữ liệu tọa độ hợp lệ
            if (tag != null && tag.ftcPose != null) {
                // Tính sai số góc (error) giữa góc nhìn camera (bearing) và mục tiêu (goalX)
                error = tag.ftcPose.bearing - goalX;

                // Nếu sai số nhỏ hơn ngưỡng cho phép (angleTolerance) thì dừng xoay
                if (Math.abs(error) < angleTolerance) {
                    rotate = 0;
                } else {
                    // 1. Tính thành phần Tỉ lệ (P Term) = Sai số * Hệ số kP
                    double pTerm = error * kP;

                    // Tính khoảng thời gian trôi qua giữa 2 vòng lặp (Delta T)
                    curTime = getRuntime();
                    double dT = curTime - lastTime;
                    if (dT <= 0) dT = 0.01; // Tránh chia cho 0

                    // 2. Tính thành phần Đạo hàm (D Term) = Tốc độ thay đổi sai số * Hệ số kD
                    double dTerm = ((error - lastError) / dT) * kD;

                    // Tổng hợp công suất xoay (P + D) và giới hạn trong khoảng [-0.4, 0.4] để an toàn
                    rotate = Range.clip(pTerm + dTerm, -0.4, 0.4);

                    // Lưu lại sai số và thời gian cho vòng lặp kế tiếp
                    lastError = error;
                    lastTime = curTime;
                }

                // Hiển thị thông tin telemetry của thẻ đang tracking lên màn hình Driver Station
                aprilTagWebcam.displayDetectionTelemetry(tag);
                telemetry.addData("Sai số (Error)", error);
                telemetry.addLine("TRẠNG THÁI: ĐANG TỰ ĐỘNG NGẮM (AUTO ALIGN ACTIVE)");
            } else {
                // Nếu bật trigger nhưng không thấy thẻ nào trước camera
                lastTime = getRuntime();
                lastError = 0;
                telemetry.addLine("TRẠNG THÁI: Đang bật Auto Align nhưng KHÔNG thấy thẻ!");
            }
        } else {
            // Nếu không giữ Left Trigger, trả quyền điều khiển xoay về cho cần gạt phải (Manual Control)
            lastTime = getRuntime();
            lastError = 0;
            rotate = -gamepad1.right_stick_x; // Xoay thủ công bằng cần phải
            telemetry.addLine("TRẠNG THÁI: Điều khiển thủ công (Manual Rotate Mode)");
        }

        // Gửi lệnh tổng hợp (tiến/lùi, trượt ngang, xoay) xuống hệ thống khung gầm MecanumDrive
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, strafe), rotate));
        telemetry.update();
    }
}
