package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Config
@TeleOp(name = "ForwardPushTest (X)", group = "quickstart")
public class CustomForwardPushTest extends LinearOpMode {
    // Toc do di thang cham khi giu nut X (co the chinh tren FTC Dashboard)
    public static double FORWARD_POWER = 0.3;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        if (!(drive.localizer instanceof MecanumDrive.DriveLocalizer)) {
            throw new IllegalStateException("CustomForwardPushTest chi dung voi MecanumDrive.DriveLocalizer");
        }
        MecanumDrive.DriveLocalizer dl = (MecanumDrive.DriveLocalizer) drive.localizer;

        drive.leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        drive.leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        drive.rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        drive.rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addData(">>", "San sang! Nhan START de bat dau.");
        telemetry.addData("Huong dan", "Giu X: di thang cham | Giu B: di lui cham | A/Dpad Down: reset ticks");
        telemetry.update();

        waitForStart();

        double initForwardAvg = forwardAvg(dl);
        int initLF = dl.leftFront.getPositionAndVelocity().position;
        int initLB = dl.leftBack.getPositionAndVelocity().position;
        int initRF = dl.rightFront.getPositionAndVelocity().position;
        int initRB = dl.rightBack.getPositionAndVelocity().position;
        boolean prevReset = false;

        while (opModeIsActive() && !isStopRequested()) {
            // Reset ticks traveled ve 0 khi bam A hoac Dpad Down
            boolean resetPressed = gamepad1.a || gamepad1.dpad_down;
            if (resetPressed && !prevReset) {
                initForwardAvg = forwardAvg(dl);
                initLF = dl.leftFront.getPositionAndVelocity().position;
                initLB = dl.leftBack.getPositionAndVelocity().position;
                initRF = dl.rightFront.getPositionAndVelocity().position;
                initRB = dl.rightBack.getPositionAndVelocity().position;
            }
            prevReset = resetPressed;

            // Giu nut X de di thang cham (hoac B de di lui ve vi tri ban dau)
            double forwardPower = 0.0;
            if (gamepad1.x) {
                forwardPower = FORWARD_POWER;
            } else if (gamepad1.b) {
                forwardPower = -FORWARD_POWER;
            }
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardPower, 0.0), 0.0));

            double lf = dl.leftFront.getPositionAndVelocity().position - initLF;
            double lb = dl.leftBack.getPositionAndVelocity().position - initLB;
            double rf = dl.rightFront.getPositionAndVelocity().position - initRF;
            double rb = dl.rightBack.getPositionAndVelocity().position - initRB;

            double ticksTraveled = forwardAvg(dl) - initForwardAvg;

            telemetry.addData("ticks traveled", "%.2f", ticksTraveled);
            telemetry.addData("distance est (in)", "%.2f", ticksTraveled * MecanumDrive.PARAMS.inPerTick);
            telemetry.addData("forward power", "%.2f", forwardPower);
            telemetry.addData("enc (LF/LB/RF/RB)", "%.0f / %.0f / %.0f / %.0f", lf, lb, rf, rb);
            telemetry.addData("Huong dan", "Giu X: di thang | Giu B: lui lai | A/Dpad Down: reset");
            telemetry.update();
        }

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    // Giong het cong thuc avgPos() trong RoadRunner ForwardPushTest
    private static double forwardAvg(MecanumDrive.DriveLocalizer dl) {
        return 0.25 * (
                dl.leftFront.getPositionAndVelocity().position
                + dl.leftBack.getPositionAndVelocity().position
                + dl.rightFront.getPositionAndVelocity().position
                + dl.rightBack.getPositionAndVelocity().position
        );
    }
}
