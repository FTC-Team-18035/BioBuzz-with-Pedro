package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE;

import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * This Utility class is to test non drivetrain motors and servos and display current positions
 */

@Utility (name="Motor/Servo Operation and Value Display")
public class ServoPositionDisplay extends LinearOpMode {

    private DcMotorEx intake;
    private DcMotorEx feeder;
    private Servo flowerPickerA;
    private Servo flowerPickerB;
    private Servo turretAzimuthA;
    private Servo turretAzimuthB;
    private Servo shooterAngleA;
    private Servo shooterAngleB;
    private Servo stopper;

    private AnalogInput stopperEncoder;

    public double convertEncoder(double encoderValue) {
        double degrees = 360 - ((encoderValue / 3.3) * 360);
        return degrees;
    }

    @Override
    public void runOpMode() {

        intake = hardwareMap.get(DcMotorEx.class, "intake");

        //intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        //intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //feeder = hardwareMap.get(DcMotorEx.class, "feeder");

        //feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        //feeder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turretAzimuthA = hardwareMap.get(Servo.class, "turretAzimuthA");
        turretAzimuthB = hardwareMap.get(Servo.class, "turretAzimuthB");
        turretAzimuthB.setDirection(REVERSE);

        shooterAngleA = hardwareMap.get(Servo.class, "shooterAngleA");
        shooterAngleB = hardwareMap.get(Servo.class, "shooterAngleB");

        //flowerPickerA = hardwareMap.get(Servo.class, "flowerPickerA");
        //flowerPickerB = hardwareMap.get(Servo.class, "flowerPickerB");

        stopper = hardwareMap.get(Servo.class, "stopper");

        stopperEncoder = hardwareMap.get(AnalogInput.class, "stopperEncoder");

        // initial servo starting positions
        initialize();


        // display instructions on driver hub
        telemetry.addLine("Hold X button to run intake/feeder");
        telemetry.addLine("Use left stick x to aim the turret");
        //telemetry.addLine("Use right stick y forward to lower the flower picker");
        telemetry.addLine("Use right stick y for shooter angle");
        telemetry.update();



        waitForStart();

        while (opModeIsActive()) {

            // get controller input
            double positionturret = (gamepad1.left_stick_x + 1) / 2;
            double positionangle = (gamepad1.right_stick_y + 1) / 2;
            //float positionangle = gamepad1.right_stick_y;
            double powerin;
            if (gamepad1.x) { powerin = 1; } else { powerin = 0; }

            // translate values to servo positions
            turretAzimuthA.setPosition(positionturret);
            turretAzimuthB.setPosition(positionturret);

          //  shooterAngleA.setPosition(positionangle);
           // shooterAngleB.setPosition(positionangle);

            stopper.setPosition(positionangle);


            //flowerPickerA.setPosition(positionpicker);
            //flowerPickerB.setPosition(positionpicker);

            //intake.setPower(powerin);
            //feeder.setPower(powerin);

            // display values on driver station
            telemetry.addData("turretA Position", turretAzimuthA.getPosition());
            telemetry.addData("turretB Position", turretAzimuthB.getPosition());
            telemetry.addData("shooterA Position", shooterAngleA.getPosition());
            telemetry.addData("shooterB Position", shooterAngleB.getPosition());
            //telemetry.addData("flowerPickerA Position", flowerPickerA.getPosition());
            //telemetry.addData("flowerPickerB Position", flowerPickerB.getPosition());
            telemetry.addData("stopper", stopper.getPosition());
            telemetry.addData("stopperEncoder", convertEncoder(stopperEncoder.getVoltage()));
            telemetry.update();

        }

        // return to start positions for shutdown
        initialize();

    }

    private void initialize() {

        // initial servo starting positions
        //intake.setPower(0);
        //feeder.setPower(0);
        turretAzimuthA.setPosition(.5);
        turretAzimuthB.setPosition(.5);
        shooterAngleA.setPosition(0.5);
        shooterAngleB.setPosition(0.5);
        //flowerPickerA.setPosition(0);
        //flowerPickerB.setPosition(0);
    }

}
