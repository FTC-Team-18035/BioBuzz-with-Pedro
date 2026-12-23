package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_HEADING;
import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_X;
import static org.firstinspires.ftc.teamcode.pedro.visualizer_playground.CoordinatesOfValue.START_Y;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class MainTeleOP_SOTM extends LinearOpMode {
   // private boolean flowerPickerState = false; // True = down, false = up
    private boolean stopperState = false; // True = down, false = up

    private double close = .5;
    private double open = .65;

    private double closedEncoder = 181;
    private double openEncoder = 119;
    private double down = .2487;
    private double up = .6685;
    double intakeCurrentPeak = 0;

    private double desiredFeedPower;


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
        follower.setPose(new Pose(48, 7, Math.toRadians(90))); // Set robot's starting pose on field TODO: Make automatic using Limelight
        follower.update();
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
            double vHeading = Math.toDegrees(follower.localizer.velocity().omega);

            turret.targetMoving(rx, ry, heading, vx, vy, vHeading); // Calculate turret angle for SOTM (pre-compensated for translational velocity)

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
            if (gamepad1.leftBumperWasPressed()) {
                stopperState = !stopperState;
            }

            // Handle feeder
            if (gamepad1.right_trigger_pressed) {
                desiredFeedPower = 1;
            }
            else if (gamepad1.left_trigger_pressed) {
                desiredFeedPower = -1;
            }
            else {
                desiredFeedPower = 0;
            }


            // Handle intake
            if (gamepad1.right_trigger_pressed) {
                intake.setPower(1);
            }
            else if (gamepad1.left_trigger_pressed) {
                intake.setPower(-1);
            }
            else {
                intake.setPower(0);
            }

            // Stop feeder if the blocker is moving
           // if (convertEncoder(stopperEncoder.getVoltage()) <= 120 || convertEncoder(stopperEncoder.getVoltage()) >= 181){
                feeder.setPower(desiredFeedPower);
           // }
           // else {
           //     feeder.setPower(0); //TODO: Determine if this should be reversed really quickly while it's moving
           //  }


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
            if (gamepad1.dpadRightWasPressed()) {
                follower.setPose(new Pose(6.125, 59.375, 0)); // In corner between wall and flower, in front of operators. Back to operator wall
                follower.localizer.update();
                follower.update();
            }
            if (gamepad1.dpadLeftWasPressed()) {
                follower.setPose(new Pose(6.125, 137.625, 0)); // In wall corner, left side of operators. Back to operator wall
                follower.localizer.update();
                follower.update();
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
            telemetry.addData("robot x", rx);
            telemetry.addData("robot y", ry);
            telemetry.addData("heading", heading);
            telemetry.addData("peak intake draw", intakeCurrentPeak);
            telemetry.update();
        }
    }
}