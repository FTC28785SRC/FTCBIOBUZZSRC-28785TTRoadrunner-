package org.firstinspires.ftc.teamcode.testactions;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Config
@TeleOp(name = "Test IMU", group = "TestActions")
public class testIMU extends LinearOpMode {
    // Cong suat quay robot bang tay cam (co the chinh tren FTC Dashboard)
    public static double TURN_POWER = 0.4;

    // Nguong toc do goc (do/giay) de xac dinh dang quay
    private static final double TURN_VEL_THRESHOLD = 2.0;

    @Override
    public void runOpMode() {
        // Su dung truc tiep cau hinh motor va IMU tu MecanumDrive
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        IMU imu = drive.lazyImu.get();

        // De FLOAT de de dang xoay robot bang tay kiem tra IMU
        DcMotorEx[] motors = {drive.leftFront, drive.leftBack, drive.rightFront, drive.rightBack};
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        imu.resetYaw();
        double lastYawDeg = 0.0;
        double totalYawDeg = 0.0;
        boolean prevResetButton = false;

        telemetry.addData(">>", "San sang test IMU. Nhan START!");
        telemetry.addData("Huong Hub", "Logo=%s | USB=%s",
                MecanumDrive.PARAMS.logoFacingDirection,
                MecanumDrive.PARAMS.usbFacingDirection);
        telemetry.update();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {
            // Reset goc Yaw ve 0 khi bam A hoac Dpad Down (bat suon len)
            boolean resetPressed = gamepad1.a || gamepad1.dpad_down;
            if (resetPressed && !prevResetButton) {
                imu.resetYaw();
                lastYawDeg = 0.0;
                totalYawDeg = 0.0;
            }
            prevResetButton = resetPressed;

            // Cho phep xoay robot bang Right Stick X hoac giu L1 (Trai) / R1 (Phai)
            double yawPower = -gamepad1.right_stick_x * TURN_POWER;
            if (gamepad1.left_bumper) {
                yawPower = TURN_POWER;
            } else if (gamepad1.right_bumper) {
                yawPower = -TURN_POWER;
            }
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), yawPower));

            // Doc goc quay va toc do goc tu IMU
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            AngularVelocity vel = imu.getRobotAngularVelocity(AngleUnit.DEGREES);

            double yawDeg = angles.getYaw(AngleUnit.DEGREES);
            double yawRad = angles.getYaw(AngleUnit.RADIANS);
            double pitchDeg = angles.getPitch(AngleUnit.DEGREES);
            double rollDeg = angles.getRoll(AngleUnit.DEGREES);

            // Tinh tong goc Yaw tich luy (khong bi nhay tu 180 sang -180)
            double deltaYaw = normalizeAngleDeg(yawDeg - lastYawDeg);
            totalYawDeg += deltaYaw;
            lastYawDeg = yawDeg;

            double zRate = vel.zRotationRate;
            String direction;
            if (zRate > TURN_VEL_THRESHOLD) {
                direction = "QUAY TRAI (+)";
            } else if (zRate < -TURN_VEL_THRESHOLD) {
                direction = "QUAY PHAI (-)";
            } else {
                direction = "DUNG YEN";
            }

            telemetry.addData("=== TEST IMU ===", "");
            telemetry.addData("Yaw (Heading)", "%.2f deg (%.3f rad)", yawDeg, yawRad);
            telemetry.addData("Tong Yaw tich luy", "%.2f deg", totalYawDeg);
            telemetry.addData("Pitch", "%.2f deg", pitchDeg);
            telemetry.addData("Roll", "%.2f deg", rollDeg);
            telemetry.addData("Toc do goc (X/Y/Z)", "%.1f / %.1f / %.1f deg/s",
                    vel.xRotationRate, vel.yRotationRate, zRate);
            telemetry.addData("Trang thai quay", direction);
            telemetry.addData("Cau hinh Hub", "Logo=%s | USB=%s",
                    MecanumDrive.PARAMS.logoFacingDirection,
                    MecanumDrive.PARAMS.usbFacingDirection);
            telemetry.addData("---------------------------", "");
            telemetry.addData("Xoay tay / Gamepad", "Right Stick X hoac L1 (Trai) / R1 (Phai)");
            telemetry.addData("Reset Yaw ve 0", "Bam A hoac Dpad Down");
            telemetry.update();
            telemetry.addData();
        }

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    private static double normalizeAngleDeg(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle <= -180.0) angle += 360.0;
        return angle;
    }
}
