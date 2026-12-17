package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Config
@TeleOp
public class FlywheelTuner_V2 extends LinearOpMode {

    /**
     * Feedforward (F) does the heavy lifting: On a flywheel, F predicts the baseline power needed for your target RPM so you don't rely on accumulated error.
     * Windup during shots: Firing balls or artifacts drops RPM fast; an I term can pile up while recovering and cause overshoot or oscillation right after a shot.
     * Battery sag is better handled by F/voltage compensation: If your steady speed is consistently low, fix F (or static friction compensation) before turning on I.
     *
     * Quick tuning order
     *   1. Zero P, I, and D (keep safety and motor direction verified).
     *   2. Tune F: Measure max velocity at full power (or tune kV / kF at your target RPM) so it sits close to the setpoint.
     *   3. Add P: Raise it gradually for faster post-shot recovery until it starts oscillating, then back off slightly.
     **/

    public static double kP = 0.02; // Proportional gain for shooter TODO: Tune SECOND
    private double kI = 0.000000; // LAST RESORT FOR CONSTANT LOW RPM
    public static double kF = 0.000067; // Feedforward gain for shooter TODO: Tune FIRST
    public static double kD = 0; // Derivative gain for shooter
    private static double curTargetVelocity;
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

        PIDFController flywheelAController;
        PIDFController flywheelBController;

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
        // Builds and resets the flywheel controllers
            flywheelAController = new PIDFController(kP, kI, kD, kF);
            flywheelBController = new PIDFController(kP, kI, kD, kF);
            flywheelAController.reset();
            flywheelBController.reset();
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

            // update pidf powers each loop
            flywheelAController.setPIDF(kP, kI, kD, kF);
            flywheelBController.setPIDF(kP, kI, kD, kF);

            double curVelocity = -flywheelA.getVelocity();
            double error = curTargetVelocity - curVelocity;



            double curPower = flywheelAController.calculate(curVelocity, curTargetVelocity);
            flywheelAController.calculate();

            // Sends calculated power value to the motors
            flywheelA.setVelocity(curPower);  // running in reverse
            flywheelB.setVelocity(curPower);

            // Telemetry
            telemetry.addLine("Hi/Lo speed toggle with right stick button");
            telemetry.addData("Target Velocity", curTargetVelocity);
            telemetry.addData("Current Velocity", "%.2f", curVelocity);
            telemetry.addData("Error", "%.4f", flywheelAController.getPositionError());
            telemetry.addLine("------------------------------");
            telemetry.addData("Tuning kF", "%.8f (D-Pad L/R)", flywheelAController.getF());
            telemetry.addData("Tuning kP", "%.8f (D-Pad U/D)", flywheelAController.getP());
            //telemetry.addData("Tuning kI", "%.8f (Bumper Left/Right)", flywheelAController.getI());
            telemetry.addData("Tuning kD", "%.8f (X/Y)", flywheelAController.getD());
            telemetry.addData("Step Size", "%.8f (B Button)", stepSizes[stepIndex]);
            telemetry.update();
        }
    }
}
