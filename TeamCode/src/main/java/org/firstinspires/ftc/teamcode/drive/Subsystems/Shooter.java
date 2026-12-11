package org.firstinspires.ftc.teamcode.drive.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.drive.FieldTragets;
import org.firstinspires.ftc.teamcode.drive.Robot;

public class Shooter {

    DcMotorEx Shooter_Motor1;
    DcMotorEx Shooter_Motor2;
    Servo Hood_Servo;
    Drive drive;

    public static double YELLOW_K_CONSTANT = 2;//todo need to calculate
    public static double ALLIANCE_K_CONSTANT = 1;//todo need to calculate
    public static double H_MAX;

    public enum ShooterState {
        IDLE,
        CALCULATING,
        TRACKING,
        FEEDING,
        VERIFYING_SHOT,
        FAULT
    }
    private ShooterState state = ShooterState.IDLE;

    private double hoodAngle;

    private FieldTragets.BallColor currentBall;

    private boolean feedStarted = false;
    private double rpmBeforeFeed;

    public static double RPM_DROP_THRESHOLD =
            Double.POSITIVE_INFINITY;//todo need to calculate

    public Shooter(HardwareMap hwmap){

        Shooter_Motor1 = hwmap.get(DcMotorEx.class,"Shooter_Motor1");
        Shooter_Motor2 = hwmap.get(DcMotorEx.class,"Shooter_Motor2");
        Hood_Servo = hwmap.get(Servo.class,"Hood_Servo");

        Shooter_Motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        Shooter_Motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        Shooter_Motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter_Motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Shooter_Motor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter_Motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Shooter_Motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Shooter_Motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public static double kV = 0;
    public static double kS = 0;//todo need to calibrate pid controller
    public static double kP = 0;

    public double targetFlyWheelRPM = 0;//todo need to calculate

    public boolean ShootRequested = false;


    public void update(){
        updateFlywheelController();
        updateHoodController();
        updateStateMachine();
    }

    public void updateFlywheelController(){
        if(state == ShooterState.IDLE ||
                state == ShooterState.FAULT ||
                targetFlyWheelRPM <=0){

                Shooter_Motor1.setPower(0);
                Shooter_Motor2.setPower(0);
        }
        setRpm(targetFlyWheelRPM);
    }
    public void updateHoodController(){

    }
    double K_Constant;
    public void updateStateMachine(){
        switch (state){
            case IDLE:
                if(ShootRequested){
                    state = ShooterState.CALCULATING;
                }
                break;
            case CALCULATING:
                FieldTragets.BallColor nextBall = Robot.ballQueue.peekFirst();

                if(nextBall == null){
                    state = ShooterState.IDLE;
                    break;
                }
                if(nextBall == FieldTragets.BallColor.YELLOW){
                    K_Constant = YELLOW_K_CONSTANT;
                    state = ShooterState.TRACKING;
                    break;
                }
                if(nextBall == FieldTragets.BallColor.RED ||
                nextBall == FieldTragets.BallColor.BLUE){
                    K_Constant = ALLIANCE_K_CONSTANT;
                    state = ShooterState.TRACKING;
                    break;
                }
                break;
            case TRACKING:
                setRpm(targetFlyWheelRPM);
                if(calculateDelta() > 0 && calculateAlpha()>73.3 && calculateAlpha() < 85){
                    Hood_Servo.setPosition(angleToServoPos(calculateAlpha()));
                    state = ShooterState.FEEDING;
                    break;
                }
                break;
            case FEEDING:
                if(!feedStarted){
                    break;
                }
                if(rpmBeforeFeed - getRpm() >= RPM_DROP_THRESHOLD){
                    state = ShooterState.VERIFYING_SHOT;
                }
                break;
            case VERIFYING_SHOT:
                onShootCompleted();
                break;
            case FAULT:
                stopFlywheel();
                break;
        }
    }
    public double targetDistance;
    public void setDistance(double distance){
        targetDistance = distance;
    }

    public double calculateDelta(){
        return 0;//todo add delata calcualtion
    }
    public double calculateAlpha(){
        return 1;//todo add alpha calculation
    }
    public ShooterState getState() {
        return state;
    }
    public void onFeedStarted() {
        if (state == ShooterState.FEEDING && !feedStarted) {
            rpmBeforeFeed = getRpm();
            feedStarted = true;
        }
    }
    public double getRpm(){
        double encoderCPM = 28;
        return ((Shooter_Motor1.getVelocity()/encoderCPM)*60);// / gearRatio;
    }

    public void setRpm(double goalRPM){
        double feedForward = (kV * goalRPM) + kS;
        double error = goalRPM - getRpm();
        double feedBack = error * kP;


        Shooter_Motor1.setPower(feedForward + feedBack);
        Shooter_Motor2.setPower(feedForward + feedBack);
    }

    public void stopFlywheel(){
        targetFlyWheelRPM = 0;
        Shooter_Motor1.setPower(0);
        Shooter_Motor2.setPower(0);

    }

    public void requestShoot(){
        ShootRequested = true;
    }


    public void onShootCompleted(){    //call on every ball that has left the robot
        Robot.ballQueue.pollFirst();
        feedStarted = false;
        state = ShooterState.IDLE;
    }



    public double angleToServoPos(double angle){
        return angle/20+1;//todo calculate angle to servo pos
    }



}
