package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Intake {
    //edit these live in the dashboard config tab
    public static double rampUpPosition = 0.5; //servo position where the ramp points straight up
    public static double rampDownDegrees = 150; //degrees the ramp moves down from straight up
    public static double rampServoRange = 300; //degrees the servo turns from 0 to 1
    public static double rampDownDirection = -1; //flip to 1 if the ramp goes the wrong way

    public DcMotorEx intake;
    public Servo rampLeft;
    public Servo rampRight; //same as left but spins the opposite way
    private boolean rampIsDown = false;

    public Intake(HardwareMap hardwareMap){
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        rampLeft = hardwareMap.get(Servo.class, "flowerRampLeft");
        rampRight = hardwareMap.get(Servo.class, "flowerRampRight");
        rampRight.setDirection(Servo.Direction.REVERSE); //same position, opposite direction
        rampUp(); //starts straight up
    }

    public void runIntake(double pwr){
        intake.setPower(pwr);
    }

    public void rampUp(){
        rampIsDown = false;
        setRamp(rampUpPosition);
    }

    public void rampDown(){
        rampIsDown = true;
        setRamp(rampUpPosition + rampDownDirection * rampDownDegrees / rampServoRange);
    }

    //moves both ramp servos together
    private void setRamp(double position){
        rampLeft.setPosition(position);
        rampRight.setPosition(position);
    }

    //switches the ramp between up and down
    public void toggleRamp(){
        if (rampIsDown) {
            rampUp();
        } else {
            rampDown();
        }
    }
}
