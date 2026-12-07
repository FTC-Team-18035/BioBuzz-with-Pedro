package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Config
@TeleOp
public class FlywheelTuner_V2 extends LinearOpMode {

    /**
     * These tuning numbers were from a velocity PIDF controller and REV HD Hex40 motor
     */

    public static double kP = 0.00003; // Proportional gain for shooter TODO: Tune 0
    public static double kI = 0.000003;
    public static double kF = 0.000377; // Feedforward gain for shooter TODO: Tune
    public static double kD = 0;
    private static double curTargetVelocity;
    private double highVelocity = 2300;  // TODO: set proper speed for flywheel motors
    private double lowVelocity = 800;

    @Override
    public void runOpMode() {

        DcMotorEx flywheelA;
        DcMotorEx flywheelB;

        DcMotorEx intake;
        DcMotorEx feeder;

        double[] stepSizes = { 0.000000001, 0.0000001, 0.000001, 0.00001, 0.0001, 0.001, 0.01, 0.1, 1.0, 10.0 };
        int stepIndex = 1;

        PIDFController flywheelAController;
        PIDFController flywheelBController;

        // duplicate telemetry to the FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheelA = hardwareMap.get(DcMotorEx.class, "flywheelA");
        flywheelB = hardwareMap.get(DcMotorEx.class, "flywheelB");

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        flywheelA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelA.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelA.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelB.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();

            flywheelAController = new PIDFController(kP, kI, kD, kF);
            flywheelBController = new PIDFController(kP, kI, kD, kF);
            flywheelAController.reset();
        // Main loop
        while (opModeIsActive()) {
            // Main code goes here, loops while opmode is running
            if (gamepad1.rightStickButtonWasPressed()) {
                if (curTargetVelocity == highVelocity) {
                    curTargetVelocity = lowVelocity;
                } else {
                    curTargetVelocity = highVelocity;
                }
            }
            if (gamepad1.bWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                kF -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadRightWasPressed()) {
                kF += stepSizes[stepIndex];
            }
            if (gamepad1.dpadDownWasPressed()) {
                kP -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadUpWasPressed()) {
                kP += stepSizes[stepIndex];
            }
            if (gamepad1.leftBumperWasPressed()) {
                kI += stepSizes[stepIndex];
            }
            if (gamepad1.rightBumperWasPressed()) {
                kI -= stepSizes[stepIndex];
            }
            if (gamepad1.yWasPressed()) {
                kD += stepSizes[stepIndex];
            }
            if (gamepad1.xWasPressed()) {
                kD -= stepSizes[stepIndex];
            }
            if (gamepad1.leftStickButtonWasPressed()) {
                curTargetVelocity = curTargetVelocity - 100;
            }

            // update pidf powers each loop
            flywheelAController.setPIDF(kP, kI, kD, kF);
            flywheelBController.setPIDF(kP, kI, kD, kF);

            double curVelocity = flywheelA.getVelocity();
            double error = curTargetVelocity - curVelocity;

            double curPower = flywheelAController.calculate(curVelocity, curTargetVelocity);
            double rawPower = curPower;
            curPower = Math.max(-1, Math.min(1, curPower)); // Clamp power to [-1, 1]
            //flywheelBController.calculate();
            flywheelA.setPower(curPower);
            flywheelB.setPower(curPower);

            telemetry.addLine("Hi/Lo speed toggle with right stick button");
            telemetry.addData("Raw Power", "%.2f", rawPower);
            telemetry.addData("Target Velocity", curTargetVelocity);
            telemetry.addData("Current Velocity", "%.2f", curVelocity);
            telemetry.addData("Error", "%.4f", error);
            telemetry.addLine("------------------------------");
            telemetry.addData("Tuning kP", "%.8f (D-Pad U/D)", flywheelAController.getP());
            telemetry.addData("Tuning kF", "%.8f (D-Pad L/R)", flywheelAController.getF());
            telemetry.addData("Tuning kI", "%.8f (Bumper Left/Right)", flywheelAController.getI());
            telemetry.addData("Tuning kD", "%.8f (X/Y)", flywheelAController.getD());
            telemetry.addData("Step Size", "%.8f (B Button)", stepSizes[stepIndex]);
            telemetry.update();
        }
    }
}
