package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import android.util.Size;

@TeleOp(name = "Hive Vision Opmode", group = "Vision")
public class HiveVisionOpmode extends LinearOpMode {
    @Override
    public void runOpMode() {
        BallDetectorPipeline baller = new BallDetectorPipeline();

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 720))
                .addProcessor(baller)
                .enableLiveView(true)
                .build();

        telemetry.addData("Status", "Initialized. Waiting for start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            BallDetectorPipeline.BallBlob red = baller.bestOf(BallDetectorPipeline.BallColor.RED);
            if (red != null) {
                telemetry.addData("red", "cx=%.2f cy=%.2f", red.cxNorm, red.cyNorm);
            } else {
                telemetry.addData("red", "Not found");
            }
            telemetry.update();
        }

        portal.close();
    }
}
