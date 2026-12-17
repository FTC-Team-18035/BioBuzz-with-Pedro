package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp
public class FlywheelTuner_PEDRO extends LinearOpMode {

    // Corrected tuning procedure (old one was incorrect):
            /*
            F is a constant term, the baseline for the system's inertia or friction.
            P is the proportional term, it makes the system react proportionally to the error
            I is the integral term, we don't usually use this for accumulated error.
            D is the derivative term, it makes the system react based on how fast the error is changing.

            Tuning order:
            F: Increase gradually just until the system starts to move, then back down just before it moves.
            P: Increase gradually just until the system starts to jitter around the setpoint, then halve it.
            I: Ignore (most of the time)
            D: Increase gradually until when changing setpoints, the system doesn't overshoot.
             */

    public static double kP = 0.0004; // Proportional gain for shooter TODO: Tune SECOND
    private double kI = 0; // LAST RESORT FOR CONSTANT LOW RPM
    public static double kF = 0.15; // Feedforward gain for shooter TODO: Tune FIRST
    public static double kD = 0.00001; // Derivative gain for shooter
    public static double curTargetVelocity = 1900;
    private double highVelocity = 1900;  //
    private double lowVelocity = 1400;

    @Override
    public void runOpMode() {

        DcMotorEx flywheelA;
        DcMotorEx flywheelB;

        DcMotorEx intake;
        DcMotorEx feeder;

        Servo shooterAngleA;
        Servo shooterAngleB;

        double[] stepSizes = { 0.000000001, 0.0000001, 0.000001, 0.00001, 0.0001, 0.001, 0.01, 0.1, 1.0, 10.0 };
        int stepIndex = 1;

        Controller flywheelPIDController;
        Controller flywheelFeedforward;
        Controller flywheelPIDFController;

        // duplicate telemetry to the FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheelA = hardwareMap.get(DcMotorEx.class, "flywheelA");
        flywheelB = hardwareMap.get(DcMotorEx.class, "flywheelB");

        shooterAngleA = hardwareMap.get(Servo.class, "shooterAngleA");
        shooterAngleB = hardwareMap.get(Servo.class, "shooterAngleB");

        //feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        //intake = hardwareMap.get(DcMotorEx.class, "intake");

        flywheelA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelA.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelA.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelB.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        shooterAngleA.setPosition(.35);
        shooterAngleB.setPosition(.35);

        waitForStart();

        // Main loop
        while (opModeIsActive()) {
            // Main code goes here, loops while opmode is running
            /*
            if (gamepad1.rightStickButtonWasPressed()) {
                if (curTargetVelocity == highVelocity) {
                    curTargetVelocity = lowVelocity;
                } else {
                    curTargetVelocity = highVelocity;
                }
            }

             */
            // B button changes the stepping value
            if (gamepad1.bWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            // F value adjustment
            if (gamepad1.dpadLeftWasPressed()) {
                kF -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadRightWasPressed()) {
                kF += stepSizes[stepIndex];
            }
            // P value adjustment
            if (gamepad1.dpadDownWasPressed()) {
                kP -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadUpWasPressed()) {
                kP += stepSizes[stepIndex];
            }
            /* DEPRECATED I TERM -----------------------

            if (gamepad1.leftBumperWasPressed()) {
                kI += stepSizes[stepIndex];
            }
            if (gamepad1.rightBumperWasPressed()) {
                kI -= stepSizes[stepIndex];
            }
            ---------------------------------------------
             */
            // D value adjustment
            if (gamepad1.yWasPressed()) {
                kD += stepSizes[stepIndex];
            }
            if (gamepad1.xWasPressed()) {
                kD -= stepSizes[stepIndex];
            }
            // Decreases velocity target by 100 with each push
            if (gamepad1.leftStickButtonWasPressed()) {
                curTargetVelocity = curTargetVelocity - 100;
            }

            flywheelPIDController = Controller.pid(kP, kI, kD);
            flywheelFeedforward = Controller.staticFeedforward(kF);
            flywheelPIDFController = Controller.sum(flywheelPIDController, flywheelFeedforward);


            // update pidf powers each loop
            double curVelocity = -flywheelA.getVelocity();
            double curPower = flywheelPIDFController.calculate(curVelocity, curTargetVelocity);

            // Sends calculated power value to the motors
            flywheelA.setPower(curPower);  // running in reverse
            flywheelB.setPower(curPower);

            // Telemetry
            telemetry.addLine("Hi/Lo speed toggle with right stick button");
            telemetry.addData("Target Velocity", curTargetVelocity);
            telemetry.addData("Current Velocity", "%.2f", curVelocity);
            telemetry.addData("Error", "%.4f", (curTargetVelocity-curVelocity));
            telemetry.addLine("------------------------------");
            telemetry.addData("Tuning kF", "%.8f (D-Pad L/R)", kF);
            telemetry.addData("Tuning kP", "%.8f (D-Pad U/D)", kP);
            //telemetry.addData("Tuning kI", "%.8f (Bumper Left/Right)", flywheelAController.getI());
            telemetry.addData("Tuning kD", "%.8f (X/Y)", kD);
            telemetry.addData("Step Size", "%.8f (B Button)", stepSizes[stepIndex]);
            telemetry.update();
        }
    }
}
