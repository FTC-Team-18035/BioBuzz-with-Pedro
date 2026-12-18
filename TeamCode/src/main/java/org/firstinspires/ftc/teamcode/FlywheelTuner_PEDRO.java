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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Trajectory;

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

    public static double kP = .000075; // Proportional gain for shooter TODO: Tune SECOND
    private double kI = 0; // LAST RESORT FOR CONSTANT LOW RPM
    public static double kF = 0.00013; // Feedforward gain for shooter TODO: Tune FIRST
    public static double kD = 0; // Derivative gain for shooter
    public static double curTargetVelocity = 1900;

    public static double launchAngle = .35;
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

        Controller flywheelPIDController;
        Controller flywheelFeedforward;
        Controller flywheelPIDFController;

        // duplicate telemetry to the FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheelA = hardwareMap.get(DcMotorEx.class, "flywheelA");
        flywheelB = hardwareMap.get(DcMotorEx.class, "flywheelB");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");

        shooterAngleA = hardwareMap.get(Servo.class, "shooterAngleA");
        shooterAngleB = hardwareMap.get(Servo.class, "shooterAngleB");

        flywheelA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelA.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelA.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelB.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        shooterAngleA.setPosition(.35);
        shooterAngleB.setPosition(.35);

        flywheelPIDController = Controller.pid(kP, kI, kD);
        flywheelFeedforward = Controller.proportionalFeedforward(kF);
        flywheelPIDFController = Controller.sum(flywheelPIDController, flywheelFeedforward);

        waitForStart();

        // Main loop
        while (opModeIsActive()) {
            // Main code goes here, loops while opmode is running

            feeder.setPower(gamepad1.right_trigger);
            intake.setPower(gamepad1.right_trigger);

            if (gamepad1.aWasPressed()) {
                flywheelPIDController = Controller.pid(kP, kI, kD);
                flywheelFeedforward = Controller.proportionalFeedforward(kF);
                flywheelPIDFController = Controller.sum(flywheelPIDController, flywheelFeedforward);
            }

            // update pidf powers each loop
            double curVelocity = -flywheelB.getVelocity();
            double error = curTargetVelocity - curVelocity;

            double ffPower = kF * curTargetVelocity;
            double pPower = kP * error;

            double curPower = ffPower + pPower;



            //double curPower = flywheelPIDFController.calculate(curTargetVelocity, error);

            // Sends calculated power value to the motors
            flywheelA.setPower(curPower);
            flywheelB.setPower(curPower);

            shooterAngleA.setPosition(launchAngle);
            shooterAngleB.setPosition(launchAngle);

            // Telemetry
            telemetry.addLine("Hi/Lo speed toggle with right stick button");
            telemetry.addData("Target Velocity", curTargetVelocity);
            telemetry.addData("Current Velocity", "%.2f", curVelocity);
            telemetry.addData("Error", "%.4f", (curTargetVelocity-curVelocity));
            telemetry.addLine("------------------------------");
            telemetry.addData("curPower", curPower);
            telemetry.update();
        }
    }
}
