package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Manually runs the turret to a target angle
@TeleOp
@Config
public class TurretTester extends LinearOpMode {
    public static double targetAngle = 180;
    private Turret turret;

    public void runOpMode() {
        turret = new Turret(hardwareMap, telemetry);

        turret.initialize();

        waitForStart();

        while(opModeIsActive()) {
            turret.setAzimuthAngle(targetAngle);
        }
    }
}

