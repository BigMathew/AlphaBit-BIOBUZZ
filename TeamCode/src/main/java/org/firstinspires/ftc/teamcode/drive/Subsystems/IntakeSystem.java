package org.firstinspires.ftc.teamcode.drive.Subsystems;

import static org.firstinspires.ftc.teamcode.drive.ConstantValues.INTAKE_DISTANCE_TRESHOLD;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_UP_POSITION;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class IntakeSystem {

    DcMotorEx Intake_LeftMotor;
    DcMotorEx Intake_RightMotor;
    DistanceSensor intakeDistanceSensor;
    ColorSensor colorSensor;

    Servo RampServoRight;
    Servo RampServoLeft;

    public enum IntakeState{
        IDLE,
        INTAKING,
        OUTTAKING
    }
    private IntakeState state = IntakeState.IDLE;
    public IntakeSystem(HardwareMap hwmap){
        Intake_LeftMotor  = hwmap.get(DcMotorEx.class, "Intake_LeftMotor");
        Intake_RightMotor = hwmap.get(DcMotorEx.class,"Intake_RightMotor");
        RampServoLeft = hwmap.get(Servo.class,"RampServoLeft");
        RampServoRight = hwmap.get(Servo.class, "RampServoRight");
        intakeDistanceSensor = hwmap.get(DistanceSensor.class, "IntakeDistanceSensor");
        colorSensor = hwmap.get(ColorSensor.class, "ColorSensor");

        Intake_RightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        Intake_LeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Intake_LeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Intake_RightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    }
    double distanceIntakeSensor;
    boolean ballDetected;
    boolean RampUp;
    double ballCount;

    public void update(){
        distanceIntakeSensor =  intakeDistanceSensor.getDistance(DistanceUnit.CM);
        if(distanceIntakeSensor < INTAKE_DISTANCE_TRESHOLD && !ballDetected){
            ballCount++;
            ballDetected = true;
        }else{
            ballDetected = false;
        }


    }



    public void Intake(){
        state = IntakeState.INTAKING;
        Intake_LeftMotor.setPower(1);
        Intake_RightMotor.setPower(1);

    }
    public void Outtake(){
        state = IntakeState.OUTTAKING;
        Intake_LeftMotor.setPower(-1);
        Intake_RightMotor.setPower(-1);
    }

    public void stopIntake(){
        state = IntakeState.IDLE;
        Intake_LeftMotor.setPower(0);
        Intake_RightMotor.setPower(0);
    }

    public void rampUp(){
        RampUp = true;
        RampServoRight.setPosition(RAMP_UP_POSITION);
        RampServoLeft.setPosition(RAMP_UP_POSITION);
    }

    public void rampDown(){
        RampUp = false;
        RampServoRight.setPosition(RAMP_DOWN_POSITION);
        RampServoLeft.setPosition(RAMP_DOWN_POSITION);
    }

    public double getDistance(DistanceUnit unit){
        if (intakeDistanceSensor != null) {
            return intakeDistanceSensor.getDistance(unit);
        }
        return 0.0;
    }

    public double getDistance(){
        return getDistance(DistanceUnit.CM);
    }
}
