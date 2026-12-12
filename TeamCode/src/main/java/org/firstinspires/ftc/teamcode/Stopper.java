package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Stopper {
    private double up = 1;
    private double down = 0;
    public Servo stopper;

    public Stopper (HardwareMap hardwaremap) {

        this.stopper = hardwareMap.get(Servo.class, "stopper");
    }
    public void initialize(){
        stopper.setPosition(1);  // set to safe midpoint position
    }

    public void raise() {
        stopper.setPosition(up); // adjust for reverse operation
    }
    public void lower() {
       stopper.setPosition(down); // adjust for reverse operation
    }
}
