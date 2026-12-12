package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_HEADING;
import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_X;
import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_Y;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class MainTeleOP extends LinearOpMode {
   // private boolean flowerPickerState = false; // True = down, false = up
    private boolean stopperState = false; // True = down, false = up

    private double close = .5;
    private double open = .65;
    private double down = .2487;
    private double up = .6685;
    double intakeCurrentPeak = 0;


    private Turret turret;
    private Follower follower;

    // Define motors and servos
    private DcMotorEx intake;
    private DcMotorEx feeder;

    //private Servo flowerPickerA;
   // private Servo flowerPickerB;
    private Servo stopper;
    private AnalogInput stopperEncoder;

    public double convertEncoder(double encoderValue) {
        double degrees = 360 - ((encoderValue / 3.3) * 360);
        return degrees;
    }


    @Override
    public void runOpMode() {
        // duplicate telemetry to the FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        // Create the Pedro follower object
        follower = Constants.create(hardwareMap);

        // Create the turret object
        turret = new Turret(hardwareMap, telemetry);

        // Configure motors and servos for use
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");

        //flowerPickerA = hardwareMap.get(Servo.class, "flowerPickerA");
        //flowerPickerB = hardwareMap.get(Servo.class, "flowerPickerB");
        stopper = hardwareMap.get(Servo.class, "stopper");

        stopperEncoder = hardwareMap.get(AnalogInput.class, "stopperEncoder");

       // if (StoredData.autoWasRun) {
         //   follower.setPose(StoredData.lastAutoPose); // use last pose of Auto to set starting position
        //} else{
            follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING))); // Set robot's starting pose on field TODO: Make automatic using Limelight
       // }

        turret.initialize(); // Zero the turret and hood

        intake.setPower(0);
        feeder.setPower(0);

        // Raise the flower picker for start
      //  flowerPickerA.setPosition(up);
      //  flowerPickerB.setPosition(1-up);
        stopper.setPosition(open);

        waitForStart();

            StoredData.autoWasRun = false; // toggle

        while (opModeIsActive()) {

            // Get the robot's current pose and velocity for SOTM
            double rx = follower.localizer.pose().x();
            double ry = follower.localizer.pose().y();
            double heading = Math.toDegrees(follower.localizer.pose().heading());
            double vx = follower.localizer.velocity().vx;
            double vy = follower.localizer.velocity().vy;
            double vHeading = follower.localizer.velocity().omega;

            turret.target(rx, ry, heading, vx, vy, vHeading); // Calculate turret angle for SOTM (pre-compensated for translational velocity)

            // Calculate drive powers for field centric control based on joystick input and robot heading, using Pedro's field centric driving
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading()
            );

            // Handle flower picker
          //  if (gamepad1.dpadUpWasPressed()) {
          //    flowerPickerState = !flowerPickerState;
         //  }
            if (gamepad1.xWasPressed()) {
                stopperState = !stopperState;
            }

            // Handle feeder
            if (gamepad1.left_trigger_pressed) {
                feeder.setPower(1);
            }
            if (gamepad1.left_trigger_pressed && gamepad1.aWasPressed()) {
                feeder.setPower(-1);
               // stopper.setPosition(open);
               // feeder.setPower(1);
            }
            else {
                feeder.setPower(0);
            }


            // Handle intake
            if (gamepad1.left_bumper) {
                intake.setPower(1);
            } else if (gamepad1.left_bumper && gamepad1.aWasPressed()) {
                feeder.setPower(-1);
              //  stopper.setPosition(close);
              //  feeder.setPower(1);
            } else {
                intake.setPower(0);
            }

            // Handle intake and feeder simultaneously
            if (gamepad1.right_trigger_pressed) {
                intake.setPower(1);
                feeder.setPower(1);
                // TODO determine optimal intake to feeder speed for controlled intake when storage is necesary
                // feeder.setPower(gamepad1.right_trigger);  // alternative variable speed feeder mapped to trigger value
            }
            else {
                intake.setPower(0);
                feeder.setPower(0);
            }

            //Update flower picker position
          // if (flowerPickerState) {
          //     flowerPickerA.setPosition(down);
         //      flowerPickerB.setPosition(1-down);
         //  }

         //   else {
         //       flowerPickerA.setPosition(up);
         //       flowerPickerB.setPosition(1-up);
         //  }
            if (stopperState) {
                stopper.setPosition(close);
            }
            else {
                stopper.setPosition(open);
            }


            // Manual relocalization points
            if (gamepad1.dpadLeftWasPressed()) {
                follower.setPose(new Pose(12, 12, Math.toRadians(90))); // Replace with the actual position (by flower close to operators?)
            }
            if (gamepad1.dpadRightWasPressed()) {
                follower.setPose(new Pose(12, 12, Math.toRadians(90))); // Replace with the actual position (in corner by garden?)
            }

            // measure intake current draw for display
            double intakeCurrent = intake.getCurrent(CurrentUnit.AMPS);
            if (intakeCurrent > intakeCurrentPeak){ intakeCurrentPeak = intakeCurrent;}


            // Update follower for field centric driving and SOTM
            ManualDrive.driveOrHold(follower, powers);
            follower.update();
            follower.localizer.update();

            // Update telemetry from classes
            turret.updateTelemetry();
            // telemetry items
            telemetry.addData("target x", rx);
            telemetry.addData("target y", ry);
            telemetry.addData("heading", heading);
            telemetry.addData("velocity",vx);
            telemetry.addData("peak intake draw", intakeCurrentPeak);
            telemetry.update();
        }
    }
}