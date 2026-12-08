package org.firstinspires.ftc.teamcode.drive.Subsystems;

import static org.firstinspires.ftc.teamcode.drive.ConstantValues.INTAKE_DISTANCE_TRESHOLD;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_UP_POSITION;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
@Configurable

public class IntakeSystem {

    DcMotorEx Intake_LeftMotor;
    DcMotorEx Intake_RightMotor;
    DistanceSensor intakeDistanceSensor;
    ColorSensor colorSensor;

    Servo RampServoRight;
    Servo RampServoLeft;
    Servo PTOServoLeft;
    Servo PTOServoRight;

    public static double ENGAGE_PTO_POSITION = 1;
    public static double DISENGAGE_PTO_POSITON = 0;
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
        PTOServoLeft = hwmap.get(Servo.class, "PTOServoLeft");
        PTOServoRight = hwmap.get(Servo.class, "PTOServoRight");
        intakeDistanceSensor = hwmap.get(DistanceSensor.class, "IntakeDistanceSensor");
        colorSensor = hwmap.get(ColorSensor.class, "ColorSensor");

        Intake_RightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        Intake_LeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Intake_LeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Intake_RightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    }
    double distanceIntakeSensor;
    boolean wasBallDetected;
    boolean RampUp;
    int pendingBallCount = 0;
    boolean isPTOEngaged;

    public void update(){
        distanceIntakeSensor =  intakeDistanceSensor.getDistance(DistanceUnit.CM);
        boolean currentlyDetected = distanceIntakeSensor < INTAKE_DISTANCE_TRESHOLD;

        if(state == IntakeState.INTAKING && currentlyDetected && !wasBallDetected){
            pendingBallCount++;
        }else if(state == IntakeState.OUTTAKING && !currentlyDetected && wasBallDetected){
            pendingBallCount--;
        }
        wasBallDetected = currentlyDetected;
    }

    public int consumeBallCountChange(){
        int change  = pendingBallCount;
        pendingBallCount = 0;
        return change;
    }



    public void EngagePTO(){
        PTOServoRight.setPosition(ENGAGE_PTO_POSITION);
        PTOServoLeft.setPosition(ENGAGE_PTO_POSITION);
        isPTOEngaged = true;
    }

    public void DisengagePTO(){
        PTOServoRight.setPosition(DISENGAGE_PTO_POSITON);
        PTOServoLeft.setPosition(DISENGAGE_PTO_POSITON);
        isPTOEngaged = false;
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

    public void toggleRamp(){
        if(RampUp){
            rampDown();
        }else{
            rampUp();
        }
    }

}
