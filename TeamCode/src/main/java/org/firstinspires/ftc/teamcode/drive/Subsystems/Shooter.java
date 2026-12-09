package org.firstinspires.ftc.teamcode.drive.Subsystems;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {

    DcMotorEx Shooter_Motor1;
    DcMotorEx Shooter_Motor2;
    Servo Hood_Servo;
    Drive drive;

    public enum ShooterState{
        IDLE,
        FEEDING,
        SHOOTIGN,
    }
    private ShooterState state = ShooterState.IDLE;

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
    public static double kS = 0;
    public static double kP = 0;

    public double targetFlyWheelRPM = 0;

    public boolean vrSaTrag = false;

    private int pendingShots = 0;


    public void update(){
        switch (state){
            case IDLE:
                if(vrSaTrag){
                    state = ShooterState.FEEDING;
                }
            case FEEDING:
                break;//todo fix shooting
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

    public void shoot(){

    }


    public void onShootCompleted(){    //call on every ball that has left the robot
       pendingShots++;
    }

    public int consumeBallCountChange(){
        int shots = pendingShots;
        pendingShots = 0;
        return shots;
    }




}
