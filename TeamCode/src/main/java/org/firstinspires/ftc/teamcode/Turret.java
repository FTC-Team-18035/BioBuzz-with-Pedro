package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Turret {
    public static double tx = 58; //in The distance from the field wall to the hives along the x axis
    public static double tay = 49; //in The distance from the field wall to the first hive along the y axis
    public static double tby = 95; //in The distance from the field wall to the second hive along the y axis
    public static double centerline = 72; //in The center of the field, where the turret should switch its target to the other side's hive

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
    public double lastVX[] = {0,0,0,0,0,0,0,0,0};
    public double lastVY[] = {0,0,0,0,0,0,0,0,0};
    public double lastVHeading[] = {0,0,0,0,0,0,0,0,0};
    public double lastVXTelemetry;
    public double lastVYTelemetry;
    public double lastVHeadingTelemetry;
    public static double VXLoPass = 1;
    public static double VYLoPass = 1;
    public static double VHeadingLoPass = 15;

    private double lastVXAvg;
    private double lastVYAvg;
    private double lastVHeadingAvg;
    private double lastVXSum = 0;
    private double lastVYSum = 0;
    private double lastVHeadingSum = 0;
    public static double lastVHeadingLoops = 8;
    public static double lastVXLoops = 8;
    public static double lastVYLoops = 8;
    private DcMotorEx flywheelA;
    private DcMotorEx flywheelB;
    public Servo turretAzimuthA;
    public Servo turretAzimuthB;
    public Servo shooterAngleA;
    public Servo shooterAngleB;
    public AnalogInput azimuthEncoder;

    public double degrees;

    public static double kP = 0.0025; // Proportional gain for shooter
    public static double kF = 0.0004345; // Feedforward gain for shooter

    private double minDistance = 30.48;
    private double maxDistance = 218.44;
    public static double minVelocityMultiplier = 2.4;
    public static double maxVelocityMultiplier = 2.9;
    public double launchVelocityMultiplier = 2.2;
    public double launchTPS;
    public boolean atSpeed;

    public enum turretState {
        TRACKING,
        WRAPPINGPOS,
        WRAPPINGNEG
    }

    private turretState currentState = turretState.TRACKING;

    private Telemetry telemetry;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry) {
        loopTime = new ElapsedTime();

        azimuthEncoder = hardwareMap.get(AnalogInput.class, "azimuthBEncoder");

        flywheelA = hardwareMap.get(DcMotorEx.class, "flywheelA");
        flywheelB = hardwareMap.get(DcMotorEx.class, "flywheelB");

        // Configure shooter motors, servos, and PIDF controllers
        flywheelA.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelA.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelB.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        this.turretAzimuthA = hardwareMap.get(Servo.class, "turretAzimuthA");
        this.turretAzimuthB = hardwareMap.get(Servo.class, "turretAzimuthB");
        this.shooterAngleA = hardwareMap.get(Servo.class, "shooterAngleA");
        this.shooterAngleB = hardwareMap.get(Servo.class, "shooterAngleB");
        this.telemetry = telemetry;
    }

    public void initialize() {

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
        currentTime = loopTime.seconds();
        deltaT = currentTime-lastTime;
        azimuth = convertEncoder(azimuthEncoder.getVoltage());
        lastVXTelemetry = vx;
        lastVYTelemetry = vy;
        lastVHeadingTelemetry = vHeading;

        // Smooth the robot's velocity readings to reduce jitter for predictive tracking
        lastVHeadingAvg = lastVHeadingSum/lastVHeading.length;  // moved sum to update method
        lastVXAvg = lastVXSum/lastVX.length;
        lastVYAvg = lastVYSum/lastVY.length;

        // Predict the robot's next pose
        getNextPose(lastVXAvg, lastVYAvg, lastVHeadingAvg, rx, ry, heading, vx, vy, vHeading, deltaT);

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

        // Sets the azimuth to the correct angle
        setAzimuthAngle(targetAngle);

        // Runs the hood servos to the calculated launch angle
        setHoodAngle(launchAngle);

        // Scale the launch velocity multiplier based on the robot's distance to the hive
        launchVelocityMultiplier = (((distance - minDistance) / (maxDistance - minDistance)) * ((maxVelocityMultiplier - minVelocityMultiplier))) + minVelocityMultiplier;

        // Runs the flywheel motors to the calculated launch velocity
        runFlywheel(launchVelocity, launchVelocityMultiplier);


        // Set all current values used to their last counterparts for predictive calculations in the next loop

        updateLastVX(vx);
        updateLastVY(vy);
        updateLastVHeading(vHeading);
        lastAzimuth = azimuth;
        lastTargetAngle = normalizeAngle(targetAngle);
        lastTime = currentTime;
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
        distance = Math.sqrt(Math.pow((tx - rx), 2) + Math.pow((ty - ry), 2));

        // Calculate the angle from the robot's pose to the hive
        absAngle = Math.toDegrees(Math.atan2((ty - ry), (tx - rx)));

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
        launchVelocityMultiplier = (((distance - minDistance) / (maxDistance - minDistance)) * ((maxVelocityMultiplier - minVelocityMultiplier))) + minVelocityMultiplier;

        // Runs the flywheel motors to the calculated launch velocity
        runFlywheel(launchVelocity, launchVelocityMultiplier);
    }

    private void getNextPose(double lastVX, double lastVY, double lastVHeading, double x, double y, double heading, double vx, double vy, double vHeading, double deltaT) {

        // Approximate the pollen's time of flight for prediction
        distance = Math.sqrt(Math.pow((tx - x), 2) + Math.pow((ty - y), 2));
        launchVelocity = Trajectory.CalculateVelocity(distance);
        launchAngle = Trajectory.CalculateAngle(distance);
        timeToGoal = (distance)/(Math.cos(Math.toRadians(launchAngle))*launchVelocity);

        // Use the time to goal to figure out the next pose that far into the future
        nextX = x + (vx)*timeToGoal + (.5)*((vx-lastVX)/deltaT)*Math.pow(timeToGoal, 2);
        nextY = y + (vy)*timeToGoal + (.5)*((vy-lastVY)/deltaT)*Math.pow(timeToGoal, 2);
        nextHeading = heading + (vHeading)*timeToGoal; //+ (.5)*((vHeading-lastVHeading)/deltaT)*Math.pow(timeToGoal, 2);

        nextVX = vx;// + ((vx-lastVX)/deltaT)*timeToGoal;
        nextVY = vy;// + ((vy-lastVY)/deltaT)*timeToGoal;
        telemetry.addData("Predicted X offset", nextX - x);
        telemetry.addData("Predicted Y offset", nextY - y);
    }

    private void updateLastVX(double vx) {
        // Shift all values in the array down one index
        lastVXSum = 0;  // clear value
        for (int i = 0; i < lastVXLoops - 1; i++) {
            lastVX[i + 1] = lastVX[i];
            lastVXSum += lastVX[i];
        }

        // Add the new value to the start of the array
        if (vx <= VXLoPass){
            vx = 0;
        }
        lastVX[0] = vx;
    }

    private void updateLastVY(double vy) {
        // Shift all values in the array down one index
        lastVYSum = 0;  // clear value
        for (int i = 0; i < lastVYLoops - 1; i++) {
            lastVY[i + 1] = lastVY[i];
            lastVYSum += lastVY[i];
        }

        if (vy <= VYLoPass){
            vy = 0;
        }
        // Add the new value to the start of the array
        lastVY[0] = vy;
    }

    private void updateLastVHeading(double vHeading) {
        // Shift all values in the array down one index
        lastVHeadingSum = 0;  // clear value
        for (int i = 0; i < lastVHeadingLoops - 1; i++) {
            lastVHeading[i + 1] = lastVHeading[i];
            lastVHeadingSum += lastVHeading[i];
        }
        if (vHeading <= VHeadingLoPass){
            vHeading = 0;
        }
        // Add the new value to the start of the array
        lastVHeading[0] = vHeading;
    }

    private double convertEncoder(double encoderValue) {
        degrees = 360-((encoderValue/3.3)*360);
        return degrees;
    }

    private void runFlywheel(double launchVelocity, double launchVelocityMultiplier) {
        /*
        The following line converts the output of the Trajectory class (cm/s) into output acceptable to the flywheel PIDF controller (ticks per second).
         */
        launchTPS = ((launchVelocity * 28) / (7.2 * Math.PI)) * launchVelocityMultiplier;

        // double launchTPS = (launchVelocity * launchAdditive)/(7.2*Math.PI);

        // Set the flywheel motor controllers to the correct calculated velocity

        double curVelocity = -flywheelB.getVelocity();
        double error = launchTPS - curVelocity;

        double ffPower = kF * launchTPS;
        double pPower = kP * error;
        double curPower = ffPower + pPower;

        flywheelA.setPower(curPower);
        flywheelB.setPower(curPower);
    }

    private void setHoodAngle(double launchAngle) {
        if (Double.isNaN(launchAngle)) {
            launchAngle = 70;
        }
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
        azimuth = convertEncoder(azimuthEncoder.getVoltage());

        // Detect the azimuth attempting to cross the 0-360 boundary directly and override to wrap around
        if (currentState == turretState.TRACKING) {
            double angleDifference = targetAngle - azimuth; //using this to determine how far apart the target and current positions are
            if (angleDifference < -180){
                currentState = turretState.WRAPPINGPOS;
                return;
            }

            else if (angleDifference > 180){
                currentState = turretState.WRAPPINGNEG;
                return;
            }
            // Standard tracking uses the continuous 0-to-1 servo range.
            else {
                servoPosition = targetAngle / 360.0;
                turretAzimuthA.setPosition(servoPosition);
                turretAzimuthB.setPosition(servoPosition);
            }
        }

        // Set the azimuth servos to 180 degrees (forcing it to take the long route) until it is within the range.
        if (currentState == turretState.WRAPPINGPOS) {
            servoPosition = 0.48;
            turretAzimuthA.setPosition(servoPosition);
            turretAzimuthB.setPosition(servoPosition);

            if (azimuth <= 180) {
                currentState = turretState.TRACKING;
            }
            return;
        }

        if (currentState == turretState.WRAPPINGNEG) {
            servoPosition = 0.52;
            turretAzimuthA.setPosition(servoPosition);
            turretAzimuthB.setPosition(servoPosition);

            if (azimuth >= 180) {
                currentState = turretState.TRACKING;
            }
        }
    }

    private double normalizeAngle(double angle) {
        if (Double.isNaN(angle)) {
            angle = 180;
        }

        angle %=360;

        if (angle < 0) {
            angle += 360;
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

    public boolean atSpeed(double speed) {
        if (Math.abs(-flywheelB.getVelocity() - speed) <= 100) {
            atSpeed = true;
        }
        else {
            atSpeed = false;
        }
        return atSpeed;
    }

    public void stopFlywheel() {
        flywheelA.setPower(0);
        flywheelB.setPower(0);
    }

    public void updateTelemetry() {
        // add all values to display in the main OpMode telemetry que
        telemetry.addData("Pollen TOF", timeToGoal);
        telemetry.addData( "Launch TPS", launchTPS);
        telemetry.addData("Current flywheel velocity", -flywheelB.getVelocity());
        telemetry.addData( "azimuth encoder", azimuth);
        telemetry.addData( "azimuth state", currentState);
        telemetry.addData( "last target angle", lastTargetAngle);
        telemetry.addData( "target angle", targetAngle);
        telemetry.addData( "servo position", servoPosition);
        telemetry.addData( "timeToGoal", timeToGoal);
        telemetry.addData( "next X", nextX);
        telemetry.addData( "next Y", nextY);
        telemetry.addData( "next Heading", nextHeading);
        telemetry.addData( "hive",ty);
        telemetry.addData( "launch velocity multiplier", launchVelocityMultiplier);
        telemetry.addData( "hood position", launchAngle);
        telemetry.addData("deltaT", deltaT);
        telemetry.addData("last target", lastTargetAngle);
        telemetry.addData("vx", lastVXTelemetry);
        telemetry.addData("vy", lastVYTelemetry);
        telemetry.addData("vHeading", lastVHeadingTelemetry);
    }
}