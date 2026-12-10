package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class BasicTeleOp extends LinearOpMode {
    private Follower follower;

    // Define motors and servos


    @Override
    public void runOpMode() {
        // Create the Pedro follower object
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72,7,Math.toRadians(90))); // Set robot's starting pose on field TODO: Make automatic using Limelight

        waitForStart();

        while (opModeIsActive()) {

            // Calculate drive powers for field centric control based on joystick input and robot heading, using Pedro's field centric driving
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            ManualDrive.driveOrHold(follower, powers);
            follower.update();
            follower.localizer.update();

            // Update telemetry
            telemetry.update();
        }
    }
}
