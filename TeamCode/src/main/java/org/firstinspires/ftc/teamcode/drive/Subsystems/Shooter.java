package org.firstinspires.ftc.teamcode.drive.Subsystems;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {

    DcMotorEx Shooter_Motor1;
    DcMotorEx Shooter_Motor2;

    Drive drive;

    public Shooter(HardwareMap hwmap){

        Shooter_Motor1 = hwmap.get(DcMotorEx.class,"Shooter_Motor1");
        Shooter_Motor2 = hwmap.get(DcMotorEx.class,"Shooter_Motor2");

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


    private int pendingShots = 0;

    public double getRpm(){
        double encoderCPM = 28;
        return ((Shooter_Motor1.getVelocity()/encoderCPM)*60);// / gearRatio;
    }

    public void stopFlywheel(){
        targetFlyWheelRPM = 0;
        Shooter_Motor1.setPower(0);
        Shooter_Motor2.setPower(0);

    }

    public void calculateFlywheelMotorPowerRPM(double distance) {
        double rpm;

        rpm = 0.0000154195 * Math.pow(distance, 4)
                - 0.00618559 * Math.pow(distance, 3)
                + 0.869772 * Math.pow(distance, 2)
                - 32.94057 * distance
                + 3258.7466;

        targetFlyWheelRPM = rpm;
    }

    public void updateFlyWheel(){
        double currentRPM = getRpm();
        double error = targetFlyWheelRPM - currentRPM;
        double power = kS + kV * targetFlyWheelRPM + kP * error;
        power = Math.max(0,Math.min(1,power));

        Shooter_Motor1.setPower(power);
        Shooter_Motor2.setPower(power);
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
