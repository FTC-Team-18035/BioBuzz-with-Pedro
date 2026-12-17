package org.firstinspires.ftc.teamcode.indevelopment;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Trajectory;

@Config
public class Turret_newController {
    public double tx = 58; //in The distance from the field wall to the hives along the x axis
    public double tay = 49; //in The distance from the field wall to the first hive along the y axis
    public double tby = 95; //in The distance from the field wall to the second hive along the y axis
    public double centerline = 72; //in The center of the field, where the turret should switch its target to the other side's hive

    public double hoodServoMax = .4351; //
    public double hoodServoMin = .344; //
    public double shooterMinAngle = 5; // degrees, minimum launch angle from horizontal
    public double shooterMaxAngle = 25; // degrees, maximum launch angle from horizontal
    private double timeToGoal;
    public double hoodServoSetpoint;
    private double ty;
    private double distance;
    private double absAngle;
    private double launchVelocity;
    private double launchAngle;
    public double targetAngle;
    private double azimuth;
    public static double servoPosition;
    private double difference;

    private ElapsedTime loopTime;
    private double lastTime = 0;
    private double currentTime;
    private double lastAzimuth = 0;
    private double lastTargetAngle = 0;
    private double deltaT;
    public double nextX;
    public double nextY;
    public double nextHeading;
    public double nextVX;
    public double nextVY;
    public double vPerp;
    public double lastVX = 0;
    public double lastVY = 0;
    public double lastVHeading = 0;
    private DcMotorEx flywheelA;
    private DcMotorEx flywheelB;
    public Servo turretAzimuthA;
    public Servo turretAzimuthB;
    public Servo shooterAngleA;
    public Servo shooterAngleB;
    public AnalogInput azimuthEncoder;
    public PIDFController flywheelAController;
    public PIDFController flywheelBController;

    public double degrees;

    private static double kP = 0.00000; // TODO - Input tuned values
    private static double kF = 0.0000;  // TODO - Input tuned values
    private static double kI = 0.000000;
    private static double kD = 0;   // TODO - Input tuned values
    private double minDistance = 30.48;
    private double maxDistance = 218.44;
    public static double minVelocityMultiplier = 2.4;
    public static double maxVelocityMultiplier = 2.9;
    public double launchVelocityMultiplier = 2.2;

    public enum turretState {
        TRACKING,
        WRAPPINGPOS,
        WRAPPINGNEG
    }

    private turretState currentState = turretState.TRACKING;

    private Telemetry telemetry;

    public Turret_newController(HardwareMap hardwareMap, Telemetry telemetry) {
        loopTime = new ElapsedTime();

        azimuthEncoder = hardwareMap.get(AnalogInput.class, "azimuthBEncoder");

        flywheelA = hardwareMap.get(DcMotorEx.class, "flywheelA");
        flywheelB = hardwareMap.get(DcMotorEx.class, "flywheelB");

        // Configure shooter motors, servos, and PIDF controllers
        flywheelA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelA.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelA.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelB.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        // Build new PIDF Controller for flywheel with tuned values
        flywheelAController = new PIDFController(kP, kI, kD, kF);
        flywheelBController = new PIDFController(kP, kI, kD, kF);

        this.turretAzimuthA = hardwareMap.get(Servo.class, "turretAzimuthA");
        this.turretAzimuthB = hardwareMap.get(Servo.class, "turretAzimuthB");
        this.shooterAngleA = hardwareMap.get(Servo.class, "shooterAngleA");
        this.shooterAngleB = hardwareMap.get(Servo.class, "shooterAngleB");
        this.telemetry = telemetry;
    }

    public void initialize() {
        double curTargetVelocity = 0;
        flywheelAController.reset();
        flywheelA.setPower(0);
        flywheelB.setPower(0);

        turretAzimuthA.setPosition(.5);
        turretAzimuthB.setPosition(.5);

        shooterAngleA.setPosition(.5);
        shooterAngleB.setPosition(.5);

        currentState = turretState.TRACKING;
    }

    public void targetMoving(double rx, double ry, double heading, double vx, double vy, double vHeading) {
        // Get all current system states for predictive tracking
        lastTime = currentTime;
        currentTime = loopTime.seconds();
        deltaT = currentTime-lastTime;
        azimuth = convertEncoder(azimuthEncoder.getVoltage());

        // Predict the robot's next pose
        getNextPose(lastVX, lastVY, lastVHeading, rx, ry, heading, vx, vy, vHeading, deltaT);

        // Figure out which hive to target based on the robot's position
        if (nextY <= centerline) {
            ty = tay;
        } else if (nextY > centerline) {
            ty = tby;
        }

        // Calculate the distance to the correct target using the formula for distance between two points
        distance = Math.sqrt(Math.pow((tx - nextX), 2) + Math.pow((ty - nextY), 2));

        // Calculate the angle from the robot's pose to the hive
        absAngle = Math.toDegrees(Math.atan2((ty - nextY), (tx - nextX)));

        // Calculate the turret target angle relative to the chassis heading
        targetAngle = nextHeading - absAngle + 180;

        // Use the trajectory class to calculate the required launch velocity and angle to goal
        launchVelocity = Trajectory.CalculateVelocity(distance);
        launchAngle = Trajectory.CalculateAngle(distance);

        // Calculate the robot's velocity perpendicular to its next shot
        vPerp = Math.cos(Math.toRadians(absAngle))*Math.sqrt(Math.pow(nextVX, 2)+Math.pow(nextVY, 2));

        // Calculate the aim offset based on the robot's translational velocity perpendicular to the shot
        double velocityOffset = Math.toRadians(Math.atan2(vPerp , (launchVelocity * Math.cos(Math.toRadians(launchAngle)))));

        // Adjust the target angle based on the velocity offset
        targetAngle += Math.toDegrees(velocityOffset);

        // Sets the azimuth to the correct angle
        setAzimuthAngle(targetAngle);

        // Runs the hood servos to the calculated launch angle
        setHoodAngle(launchAngle);

        // Scale the launch velocity multiplier based on the robot's distance to the hive
        //launchVelocityMultiplier = (((distance - minDistance) / (maxDistance - minDistance)) * ((maxVelocityMultiplier - minVelocityMultiplier))) + minVelocityMultiplier;

        // Runs the flywheel motors to the calculated launch velocity
        runFlywheel(launchVelocity, distance);


        // Set all current values used to their last counterparts for predictive calculations in the next loop
        lastVX = vx;
        lastVY = vy;
        lastVHeading = vHeading;
        lastAzimuth = azimuth;
        lastTargetAngle = normalizeAngle(targetAngle);
    }

    public void target(double rx, double ry, double heading) {
        azimuth = convertEncoder(azimuthEncoder.getVoltage());

        // Figure out which hive to target based on the robot's position
        if (ry <= centerline) {
            ty = tay;
        } else if (ry > centerline) {
            ty = tby;
        }

        // Calculate the distance to the correct target using the formula for distance between two points
        distance = Math.sqrt(Math.pow((rx - nextX), 2) + Math.pow((rx - nextY), 2));

        // Calculate the angle from the robot's pose to the hive
        absAngle = Math.toDegrees(Math.atan2((ty - ry), (tx - ry)));

        // Calculate the turret target angle relative to the chassis heading
        targetAngle = heading - absAngle + 180;

        // Use the trajectory class to calculate the required launch velocity and angle to goal
        launchVelocity = Trajectory.CalculateVelocity(distance);
        launchAngle = Trajectory.CalculateAngle(distance);

        // Sets the azimuth to the correct angle
        setAzimuthAngle(targetAngle);

        // Runs the hood servos to the calculated launch angle
        setHoodAngle(launchAngle);

        // Scale the launch velocity multiplier based on the robot's distance to the hive
        //launchVelocityMultiplier = (((distance - minDistance) / (maxDistance - minDistance)) * ((maxVelocityMultiplier - minVelocityMultiplier))) + minVelocityMultiplier;

        // Runs the flywheel motors to the calculated launch velocity
        runFlywheel(launchVelocity, distance);
    }

    private void getNextPose(double lastVX, double lastVY, double lastVHeading, double x, double y, double heading, double vx, double vy, double vHeading, double deltaT) {

        /*
        This method uses the "last" and "current" robot poses and X velocities to predict what the robot's position and velocity is going to be the next loop, to
        compensate for system latency (both hardware and software). It figures out the displacement over the last loop, velocity and acceleration, calculates
        how far the turret had to move the last loop and how long that adjustment takes, then predicts that duration into the future.
         */

        // Approximate how long it took the turret to make its last adjustment, then its next, normalized to a positive number
        timeToGoal = (distance*2.54)/(Math.cos(Math.toRadians(launchAngle))*launchVelocity);

        // Use the turret's last time to goal to figure out the next pose that far into the future
        nextX = x + (vx)* timeToGoal + (.5)*((vx-lastVX)/deltaT)*Math.pow(timeToGoal, 2);
        nextY = y + (vy)* timeToGoal + (.5)*((vy-lastVY)/deltaT)*Math.pow(timeToGoal, 2);
        nextHeading = heading + (vHeading)* timeToGoal + (.5)*((vHeading-lastVHeading)/deltaT)*Math.pow(timeToGoal, 2);

        nextVX = vx + ((vx-lastVX)/deltaT)* timeToGoal;
        nextVY = vy + ((vy-lastVY)/deltaT)* timeToGoal;
    }

    private double convertEncoder(double encoderValue) {
        degrees = 360-((encoderValue/3.3)*360);
        return degrees;
    }
    
    private void runFlywheel(double launchVelocity, double launchVelocityMultiplier) {
        /*
        The following line converts the output of the Trajectory class (cm/s) into output acceptable to the flywheel PIDF controller (ticks per second).
         */
        double launchTPS = ((launchVelocity * 28) / (7.2 * Math.PI)) * launchVelocityMultiplier;

        double curVelocity = flywheelA.getVelocity(); // get current flywheel velocity reading

        double curPower = flywheelAController.calculate(curVelocity, launchTPS);  // Calculate power according to controller

        curPower = Math.max(-1, Math.min(1, curPower)); // Clamp power to [-1, 1]

        flywheelA.setPower(curPower); // send power to flywheels
        flywheelB.setPower(curPower);
    }

    private void setHoodAngle(double launchAngle) {
        // Maps the launch angle input to the corresponding value within the hood servos' range
        launchAngle = 90 - launchAngle;
        if (launchAngle > shooterMaxAngle) {launchAngle = shooterMaxAngle;}
        if (launchAngle < shooterMinAngle) {launchAngle = shooterMinAngle;}

        hoodServoSetpoint = ((launchAngle - shooterMinAngle) / (shooterMaxAngle - shooterMinAngle)) * (hoodServoMax - hoodServoMin) + hoodServoMin;

        // Sets both hood servos to the calculated position
        shooterAngleA.setPosition(hoodServoSetpoint);
        shooterAngleB.setPosition(hoodServoSetpoint);
    }

    public void setAzimuthAngle(double targetAngle) {
        // Normalize the target angle to be from 0 to 360 degrees
        targetAngle = normalizeAngle(targetAngle);

        // Detect the azimuth attempting to cross the 0-360 boundary directly and override to wrap around
        if (currentState == turretState.TRACKING && ((lastTargetAngle >= 358) && (targetAngle <= 3))) {
            currentState = turretState.WRAPPINGPOS;
        }
        if (currentState == turretState.TRACKING && ((lastTargetAngle <= 3) && (targetAngle >= 358))) {
            currentState = turretState.WRAPPINGNEG;
        }

        // Set the azimuth servos to 180 degrees (forcing it to take the long route) until it is within the range.
        if (currentState == turretState.WRAPPINGPOS) {
            servoPosition = 0.48;
            turretAzimuthA.setPosition(servoPosition);
            turretAzimuthB.setPosition(servoPosition);

            if (azimuth <= 180) {
                currentState = turretState.TRACKING;
            }
        }

        if (currentState == turretState.WRAPPINGNEG) {
            servoPosition = 0.52;
            turretAzimuthA.setPosition(servoPosition);
            turretAzimuthB.setPosition(servoPosition);

            if (azimuth >= 180) {
                currentState = turretState.TRACKING;
            }
        }

        // Standard tracking uses the continuous 0-to-1 servo range.
        if (currentState == turretState.TRACKING) {
            servoPosition = targetAngle / 360.0;
            turretAzimuthA.setPosition(servoPosition);
            turretAzimuthB.setPosition(servoPosition);
        }
    }

    private double normalizeAngle(double angle) {
        // This comment is useless, the method is self explanatory
        if (angle < 0) {
            angle += 360;
        }

        if (angle > 360) {
            angle -= 360;
        }
        return angle;
    }

    public double checkAzimuthAngle(double tolerance) {
        // Use this for setting feeder power in MainTeleOP once everything is calibrated properly.
        difference = Math.abs(convertEncoder(azimuthEncoder.getVoltage())-targetAngle);

        if (difference <= tolerance){
            return 1;
        }
        else {
            return 0;
        }
    }

    public void stopFlywheel() {
        flywheelA.setPower(0);
        flywheelB.setPower(0);
    }
    
    public void updateTelemetry() {
        // add all values to display in the main OpMode telemetry que
        telemetry.addData( "Launch TPS", ((launchVelocity * 28) / (7.2 * Math.PI)) * launchVelocityMultiplier);
        telemetry.addData( "azimuth encoder", azimuth);
        telemetry.addData( "azimuth state", currentState);
        telemetry.addData( "last target angle", lastTargetAngle);
        telemetry.addData( "target angle", targetAngle);
        telemetry.addData( "servo position", (targetAngle / 360));
        telemetry.addData( "timeToGoal", timeToGoal);
        telemetry.addData( "next X", nextX);
        telemetry.addData( "next Y", nextY);
        telemetry.addData( "next Heading", nextHeading);
        telemetry.addData( "hive",ty);
        telemetry.addData( "launch velocity multiplier", launchVelocityMultiplier);
        telemetry.addData( "hood position", launchAngle);

    }
}