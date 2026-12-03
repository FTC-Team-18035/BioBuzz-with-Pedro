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
public class FlywheelTuner_New extends LinearOpMode {

    public static double kP = 5.6; // Proportional gain for shooter TODO: Tune
    public double kI = 0;
    public static double kF = 2.3; // Feedforward gain for shooter TODO: Tune
    public static double kD = 2.4;
    private static double curTargetVelocity;
    private double highVelocity = 2000;
    private double lowVelocity = 900;

    @Override
    public void runOpMode() {

        DcMotorEx flywheelA;
        DcMotorEx flywheelB;

        DcMotorEx intake;
        DcMotorEx feeder;

        double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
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

            flywheelAController = new PIDFController(kP, 0, kD, kF);
            flywheelBController = new PIDFController(kP, 0, kD, kF);

        // Main loop
        while (opModeIsActive()) {
            // Main code goes here, loops while opmode is running
            if (gamepad1.yWasPressed()) {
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
                kP += stepSizes[stepIndex];
            }
            if (gamepad1.dpadUpWasPressed()) {
                kP -= stepSizes[stepIndex];
            }
            if (gamepad1.left_bumper) {
                kD += stepSizes[stepIndex];
            }
            if (gamepad1.right_bumper) {
                kD -= stepSizes[stepIndex];
            }

            // update pidf powers each loop
            flywheelAController.setPIDF(kP, 0, kD, kF);
            flywheelBController.setPIDF(kP, 0, kD, kF);

            double curPower = flywheelAController.calculate(flywheelA.getVelocity(), curTargetVelocity);
            //flywheelBController.calculate();
            flywheelA.setPower(curPower);
            flywheelB.setPower(curPower);

            feeder.setPower(gamepad1.right_trigger-.1);
            intake.setPower(gamepad1.right_trigger);

            double curVelocity = -flywheelA.getVelocity();
            double error = curTargetVelocity - curVelocity;

            telemetry.addData("Target Velocity", curTargetVelocity);
            telemetry.addData("Current Velocity", "%.2f", curVelocity);
            telemetry.addData("Error", "%.2f", error);
            telemetry.addLine("------------------------------");
            telemetry.addData("Tuning kP", "%.4f (D-Pad U/D)", flywheelAController.getP());
            telemetry.addData("Tuning kF", "%.4f (D-Pad L/R)", flywheelAController.getF());
            telemetry.addData("Tuning kD", "%.4f (Bumper Left/Right)", flywheelAController.getD());
            telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
            telemetry.update();
        }
    }
}
