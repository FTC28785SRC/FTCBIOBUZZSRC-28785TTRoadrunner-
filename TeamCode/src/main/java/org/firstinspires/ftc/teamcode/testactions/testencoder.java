package org.firstinspires.ftc.teamcode.testactions;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Config
@TeleOp(name = "Test Encoder", group = "TestActions")
public class testencoder extends LinearOpMode {
    // Cong suat test tung banh (co the chinh truc tiep tren FTC Dashboard)
    public static double TEST_POWER = 0.3;

    // So tick tren 1 vong truc ra (REV HD Hex 20:1 = 560, GoBILDA 312RPM = 537.7)
    public static double TICKS_PER_REV = 560.0;

    // Nguong tick toi thieu de xac nhan encoder co thay doi
    private static final int MOVE_THRESHOLD_TICKS = 5;

    private MecanumDrive drive;

    private int lfOffset, lbOffset, rfOffset, rbOffset;
    private boolean prevResetButton = false;

    @Override
    public void runOpMode() {
        // Su dung truc tiep cau hinh motor (ten, chieu quay, BulkCachingMode) tu MecanumDrive
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // De FLOAT de co the quay banh bang tay kiem tra encoder de dang
        DcMotorEx[] motors = {drive.leftFront, drive.leftBack, drive.rightFront, drive.rightBack};
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        resetOffsets();

        telemetry.addData(">>", "San sang test encoder. Nhan START!");
        telemetry.addData("Luu y", "Co the quay banh bang tay hoac dung nut tren gamepad 1");
        telemetry.update();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {
            // Reset so dem ve 0 khi bam Dpad Down (bat suon len de tranh spam)
            boolean resetPressed = gamepad1.dpad_down;
            if (resetPressed && !prevResetButton) {
                resetOffsets();
            }
            prevResetButton = resetPressed;

            // Dieu khien cong suat tung banh hoac ca 4 banh
            double stickDrive = -gamepad1.left_stick_y;
            double lfPower;
            double lbPower;
            double rfPower;
            double rbPower;

            if (gamepad1.dpad_up) {
                lfPower = TEST_POWER;
                lbPower = TEST_POWER;
                rfPower = TEST_POWER;
                rbPower = TEST_POWER;
            } else if (Math.abs(stickDrive) > 0.05) {
                lfPower = stickDrive;
                lbPower = stickDrive;
                rfPower = stickDrive;
                rbPower = stickDrive;
            } else {
                // Giu nut de quay rieng tung banh:
                // Y = leftFront, A = leftBack, X = rightFront, B = rightBack
                lfPower = gamepad1.y ? TEST_POWER : 0.0;
                lbPower = gamepad1.a ? TEST_POWER : 0.0;
                rfPower = gamepad1.x ? TEST_POWER : 0.0;
                rbPower = gamepad1.b ? TEST_POWER : 0.0;
            }

            drive.leftFront.setPower(lfPower);
            drive.leftBack.setPower(lbPower);
            drive.rightFront.setPower(rfPower);
            drive.rightBack.setPower(rbPower);

            // Doc vi tri va van toc encoder tu cac motor cua MecanumDrive
            int lfPos = drive.leftFront.getCurrentPosition() - lfOffset;
            int lbPos = drive.leftBack.getCurrentPosition() - lbOffset;
            int rfPos = drive.rightFront.getCurrentPosition() - rfOffset;
            int rbPos = drive.rightBack.getCurrentPosition() - rbOffset;

            double lfVel = drive.leftFront.getVelocity();
            double lbVel = drive.leftBack.getVelocity();
            double rfVel = drive.rightFront.getVelocity();
            double rbVel = drive.rightBack.getVelocity();

            telemetry.addData("=== TEST ENCODER 4 BANH ===", "");
            addWheelTelemetry("leftFront (P0 | Y)", lfPos, lfVel, lfPower);
            addWheelTelemetry("leftBack  (P1 | A)", lbPos, lbVel, lbPower);
            addWheelTelemetry("rightFront(P3 | X)", rfPos, rfVel, rfPower);
            addWheelTelemetry("rightBack (P2 | B)", rbPos, rbVel, rbPower);
            telemetry.addData("---------------------------", "");
            telemetry.addData("Giu Y/A/X/B", "Quay rieng tung banh (power=%.2f)", TEST_POWER);
            telemetry.addData("Giu Dpad Up", "Quay ca 4 banh tien");
            telemetry.addData("Left Stick Y", "Dieu chinh toc do ca 4 banh");
            telemetry.addData("Bam Dpad Down", "Reset so tick ve 0");
            telemetry.update();
        }

        // Dam bao tat het motor khi dung OpMode
        for (DcMotorEx motor : motors) {
            motor.setPower(0);
        }
    }

    private void resetOffsets() {
        lfOffset = drive.leftFront.getCurrentPosition();
        lbOffset = drive.leftBack.getCurrentPosition();
        rfOffset = drive.rightFront.getCurrentPosition();
        rbOffset = drive.rightBack.getCurrentPosition();
    }

    private void addWheelTelemetry(String label, int ticks, double velocity, double power) {
        double revs = TICKS_PER_REV > 0 ? ticks / TICKS_PER_REV : 0.0;
        String status;
        if (ticks >= MOVE_THRESHOLD_TICKS) {
            status = "OK (+)";
        } else if (ticks <= -MOVE_THRESHOLD_TICKS) {
            status = "OK (-)";
        } else {
            status = "CHUA DOI";
        }

        telemetry.addData(label, "ticks=%d | vong=%.2f | vel=%.1f | pwr=%.2f [%s]",
                ticks, revs, velocity, power, status);
    }
}
