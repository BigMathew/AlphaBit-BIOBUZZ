package org.firstinspires.ftc.teamcode.drive.Subsystems;

import android.graphics.Point;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
@Config
public class Turret {

    Servo RightTurret_Servo;
    Servo LeftTurret_Servo;

//    public static double RIGHT_TURRET_SERVO_INIT_POS = 0.5;
//    public static double RIGHT_TURRET_SERVO_MAX_POS = 1;
//    public static double RIGHT_TURRET_SERVO_MIN_POS = 0;
//    public static double LEFT_TURRET_SERVO_INIT_POS = 0.5;
//    public static double LEFT_TURRET_SERVO_MAX_POS = 1;
//    public static double LEFT_TURRET_SERVO_MIN_POS = 0;

    public static double MAX_TURRET_POS = 1;
    public static double MIN_TURRET_POS = 0;
    public static double INIT_TURRET_POS = 0.5;
    public static double FORWARD_SERVO_POS = 0.74;
    public static double SERVO_POS_PER_DEGREE = -0.002556;



    public Turret(HardwareMap hwmap){
        RightTurret_Servo = hwmap.get(Servo.class, "RightServo");
        LeftTurret_Servo = hwmap.get(Servo.class, "LeftServo");

        RightTurret_Servo.setDirection(Servo.Direction.FORWARD);
        LeftTurret_Servo.setDirection(Servo.Direction.FORWARD);
    }

    public void turretServoInit(){
        RightTurret_Servo.setPosition(INIT_TURRET_POS);
        LeftTurret_Servo.setPosition(INIT_TURRET_POS);
    }

    public void setTurretPosition(double position){
        position = Math.max(
                MIN_TURRET_POS,
                Math.min(position,MAX_TURRET_POS));
        RightTurret_Servo.setPosition(position);
        LeftTurret_Servo.setPosition(position);
    }

    private double getTargetAngle(double robotX, double robotY,
                                  double targetX, double targetY) {

        return Math.toDegrees(
                Math.atan2(targetY - robotY, targetX - robotX)
        );
    }

    public void aimAt(double robotX, double robotY,
                      double robotHeading, Point target){

        double targetAngle = getTargetAngle(robotX,robotY, target.x,target.y);

        double turretAngle = normalizeAngle(targetAngle - robotHeading);

        double turretPosition = angleToServo(turretAngle);

        setTurretPosition(turretPosition);
    }

    private double normalizeAngle(double angle) {

        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;

        return angle;
    }

    private double angleToServo(double angle) {

        return FORWARD_SERVO_POS + (angle * SERVO_POS_PER_DEGREE);//SERVO_POS_PER_DEGREE = (servoPos at a known angle like 90 deg - FORWARD_SERVO_POS)/known angle like 90 deg
    }

}
