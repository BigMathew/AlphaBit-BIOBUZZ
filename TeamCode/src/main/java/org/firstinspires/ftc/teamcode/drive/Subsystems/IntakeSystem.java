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
import org.firstinspires.ftc.teamcode.drive.FieldTragets;
import org.firstinspires.ftc.teamcode.drive.Robot;

import java.util.ArrayDeque;
import java.util.Deque;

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

    public static double INIT_RIGHT_RAMP_SERVO_POSITION = 0;
    public static double INIT_LEFT_RAMP_SERVO_POSITION = 0;
    public static double INIT_RIGHT_PTO_SERVO_POSITION = 0;//todo set init positions
    public static double INIT_LEFT_PTO_SERVO_POSITION = 0;


    public static double ENGAGE_PTO_POSITION = 1;
    public static double DISENGAGE_PTO_POSITON = 0;

    public enum IntakeState{
        IDLE,
        INTAKING,
        OUTTAKING,
        FEEDING
    }
    private IntakeState state = IntakeState.IDLE;
    private IntakeState stateBeforeReject = IntakeState.IDLE;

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
    public double distanceIntakeSensor;
    boolean wasBallDetected;
    boolean RampUp;
    private boolean rejectingBall = false;
    boolean isPTOEngaged;
    private  FieldTragets.Alliance alliance;

    public void setAlliance(FieldTragets.Alliance alliance) {
        this.alliance = alliance;
    }

    public void update(){
        distanceIntakeSensor =  intakeDistanceSensor.getDistance(DistanceUnit.CM);
        boolean currentlyDetected = distanceIntakeSensor < INTAKE_DISTANCE_TRESHOLD;

        if (state == IntakeState.INTAKING || state == IntakeState.FEEDING) {
            if (currentlyDetected && !wasBallDetected) {
                handleNewBall();
            }
        }
        if(state == IntakeState.INTAKING && Robot.ballQueue.size()>=4) {
            stopIntake();
        }

        wasBallDetected = currentlyDetected;
    }

    private void handleNewBall(){
        FieldTragets.BallColor color = classifyBall();

        if(isOppositeAllianceColor(color)){
            rejectionRequested = true;
            return;
        }

        if(Robot.ballQueue.size()>=4){
            return;
        }
        if(color == FieldTragets.BallColor.YELLOW || isAllianceColor(color)){
            Robot.ballQueue.addLast(color);
        }
    }

    private FieldTragets.BallColor classifyBall(){
        int argb = colorSensor.argb();
        if(argb == Robot.YELLOW_ARGB){
            return FieldTragets.BallColor.YELLOW;
        }

        if (alliance == FieldTragets.Alliance.RED){
            if (argb == Robot.RED_ARGB) return FieldTragets.BallColor.RED;
            if (argb == Robot.BLUE_ARGB) return FieldTragets.BallColor.BLUE;
        } else if (alliance == FieldTragets.Alliance.BLUE) {
            if (argb == Robot.BLUE_ARGB) return FieldTragets.BallColor.BLUE;
            if (argb == Robot.RED_ARGB) return FieldTragets.BallColor.RED;
        }
        return FieldTragets.BallColor.UNKNOWN;

    }

    private boolean isAllianceColor(FieldTragets.BallColor color) {
        return (alliance == FieldTragets.Alliance.RED && color == FieldTragets.BallColor.RED)
                || (alliance == FieldTragets.Alliance.BLUE && color == FieldTragets.BallColor.BLUE);
    }
    private boolean isOppositeAllianceColor(FieldTragets.BallColor color) {
        return (alliance == FieldTragets.Alliance.RED && color == FieldTragets.BallColor.BLUE)
                || (alliance == FieldTragets.Alliance.BLUE && color == FieldTragets.BallColor.RED);
    }

    private boolean rejectionRequested = false;

    public boolean isRejectionRequested(){
        return rejectionRequested;
    }

    public void clearRejectionRequested(){
        rejectionRequested = false;
    }

    public boolean hasValidBallAtIntake(){
        if(distanceIntakeSensor>=INTAKE_DISTANCE_TRESHOLD){
            return false;
        }

        FieldTragets.BallColor color = classifyBall();

        return color == FieldTragets.BallColor.YELLOW || isAllianceColor(color);
    }

    public boolean isIntakeClear(){
        return Double.isFinite(distanceIntakeSensor) && distanceIntakeSensor>=INTAKE_DISTANCE_TRESHOLD;
    }


    public void initIntakeServos(){
        RampServoLeft.setPosition(INIT_LEFT_RAMP_SERVO_POSITION);
        RampServoRight.setPosition(INIT_RIGHT_RAMP_SERVO_POSITION);

        PTOServoLeft.setPosition(INIT_LEFT_PTO_SERVO_POSITION);
        PTOServoRight.setPosition(INIT_RIGHT_PTO_SERVO_POSITION);
    }
    public void engagePTO(){
        PTOServoRight.setPosition(ENGAGE_PTO_POSITION);
        PTOServoLeft.setPosition(ENGAGE_PTO_POSITION);
        isPTOEngaged = true;
    }

    public void disengagePTO(){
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

    public void Feed(){
        engagePTO();

        state = IntakeState.FEEDING;

        Intake_LeftMotor.setPower(1);
        Intake_LeftMotor.setPower(1);
    }
    public void stopFeeding(){
        stopIntake();
        disengagePTO();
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
