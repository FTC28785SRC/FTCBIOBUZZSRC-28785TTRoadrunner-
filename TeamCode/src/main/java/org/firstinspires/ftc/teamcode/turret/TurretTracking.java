package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp
public class TurretTracking extends OpMode {


     TurretMechanism turretMechanism = new TurretMechanism(hardwareMap);

    MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

    @Override
    public void init() {

    }

    @Override
    public void loop() {

    }
}
