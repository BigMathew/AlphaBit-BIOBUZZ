package org.firstinspires.ftc.teamcode.drive.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.drive.FieldTargets;
import org.firstinspires.ftc.teamcode.drive.Robot;

public class Shooter {

    DcMotorEx Shooter_Motor1;
    DcMotorEx Shooter_Motor2;
    Servo Hood_Servo;
    Drive drive;
    //todo max hood angle is 85 and min is 72
    public static double YELLOW_K_CONSTANT = 0.0027;//todo need to calculate
    public static double ALLIANCE_K_CONSTANT = 0.0047;//todo need to calculate
    public double vitezaLansare;
    public static double H_TARGET =1.23;//m
    public static double H_MAX = 1.45;
    private static final double MIN_ANGLE = 73.3;
    private static final double MAX_ANGLE = 85;
    public static double gravitationalAccel = 9.81;
    public static double SERVO_AT_MIN_ANGLE = 0.724;
    public static double SERVO_AT_MAX_ANGLE = 0.440;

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

    private FieldTargets.BallColor currentBall;

    private boolean feedStarted = false;
    private double rpmBeforeFeed;

    public static double RPM_DROP_THRESHOLD = 50;//todo need to calculate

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

    public static double kV = 0.00018;
    public static double kS = 0.065;
    public static double kP = 0.00005;

    public double targetFlyWheelRPM = 0;

    public boolean ShootRequested = false;


    public void update(){
        updateFlywheelController();
        updateHoodController();
        updateStateMachine();
    }

    public void updateFlywheelController(){
        if(state == ShooterState.IDLE || state == ShooterState.FAULT || targetFlyWheelRPM <=0){

                Shooter_Motor1.setPower(0);
                Shooter_Motor2.setPower(0);
                return;
        }
        setRpm(targetFlyWheelRPM);
    }
    public void updateHoodController(){
        hoodSolutionValid = false;

        if(state == ShooterState.IDLE || state == ShooterState.CALCULATING|| state == ShooterState.FAULT){
            return;
        }

        targetFlyWheelRPM = 0;
        if (!Double.isFinite(targetDistance) || targetDistance <= 0 ||
                !Double.isFinite(K_Constant) || K_Constant <= 0) {
            return;
        }
        double goalSpeed = calculateGoalSpeed(targetDistance);
        if (!Double.isFinite(goalSpeed) || goalSpeed <= 0) {
            return;
        }
        // K converts encoder ticks/s to m/s. Keep regulating even while feeding is blocked.
        targetFlyWheelRPM = goalSpeed / K_Constant * 60 / 28;

        vitezaLansare = calculateLaunchSpeed(K_Constant,Shooter_Motor1.getVelocity());//todo vezi daca da negativ bagi minus

        if (!Double.isFinite(vitezaLansare) || vitezaLansare <= 0) {
            return;
        }
        double delta = calculateDelta(vitezaLansare,targetDistance,H_TARGET);

        if(!Double.isFinite(delta) || delta<0){
            return;
        }

        double alpha = calculateAlpha(vitezaLansare,delta,targetDistance);

        if (!Double.isFinite(alpha) || alpha <= MIN_ANGLE) {
            return;
        }

        if (alpha > MAX_ANGLE) {

            double h_prime = calculateHprime(
                    vitezaLansare,
                    targetDistance
            );

            if (!Double.isFinite(h_prime) ||
                    h_prime < H_TARGET ||
                    h_prime > H_MAX) {
                return;
            }

            alpha = MAX_ANGLE;
        }

        double servoPosition = angleToServoPos(alpha);
        if(!Double.isFinite(servoPosition) || servoPosition<0 || servoPosition > 1){
            return;
        }

        hoodAngle = alpha;

        Hood_Servo.setPosition(servoPosition);

        hoodSolutionValid = true;

    }
    double K_Constant;
    private boolean hoodSolutionValid = false;
    public void updateStateMachine(){
        switch (state){
            case IDLE:
                if(ShootRequested){
                    state = ShooterState.CALCULATING;
                }
                break;
            case CALCULATING:
                FieldTargets.BallColor nextBall = Robot.ballQueue.peekFirst();

                if(nextBall == null){
                    state = ShooterState.IDLE;
                    break;
                }
                if(nextBall == FieldTargets.BallColor.YELLOW){
                    K_Constant = YELLOW_K_CONSTANT;
                    state = ShooterState.TRACKING;
                    break;
                }
                if(nextBall == FieldTargets.BallColor.RED ||
                nextBall == FieldTargets.BallColor.BLUE){
                    K_Constant = ALLIANCE_K_CONSTANT;
                    state = ShooterState.TRACKING;
                    break;
                }
                break;
            case TRACKING:
                if(hoodSolutionValid){
                    state = ShooterState.FEEDING;
                }
                break;
            case FEEDING:
                if(!feedStarted){
                    if(!hoodSolutionValid){
                        state = ShooterState.TRACKING;
                    }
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

    public boolean canInterupt() {
        switch (state) {
            case IDLE:
            case CALCULATING:
            case TRACKING:
                return true;

            case FEEDING:
                return !feedStarted;

            case VERIFYING_SHOT:
            case FAULT:
                return false;

            default:
                return false;
        }
    }

    public void cancelShooting(){
        if(!canInterupt()){
            return;
        }
        ShootRequested = false;
        feedStarted = false;
        stopFlywheel();
        state = ShooterState.IDLE;
    }

    public double targetDistance;
    public void setDistance(double distance){
        targetDistance = distance;
    }

    public double calculateDelta( double launchSpeeed ,double distance, double h ){//targetDistance & getRPM();
        return Math.pow(launchSpeeed,4)
                -2*gravitationalAccel
                *h
                *Math.pow(launchSpeeed,2)
                -Math.pow(gravitationalAccel,2)
                *Math.pow(distance,2);
    }
     public double calculateLaunchSpeed(double k, double MotorVelocity){
        return k*MotorVelocity;
     }
    public double calculateAlpha(double launchSpeed,double delta,double distance){

        return Math.toDegrees(Math.atan(
                (Math.pow(launchSpeed, 2) + Math.sqrt(delta))
                        / (gravitationalAccel * distance)
        ));
    }

    public double calculateGoalSpeed(double distance){
        double criticalAngle = Math.toDegrees(Math.atan2(H_TARGET + Math.hypot(distance, H_TARGET), distance));
        if(criticalAngle > MAX_ANGLE) {
            return Double.NaN;
        }
        double angle = Math.toRadians((Math.max(MIN_ANGLE, criticalAngle) + MAX_ANGLE) / 2);
        double horizontal = distance / Math.cos(angle);
        return Math.sqrt(gravitationalAccel * horizontal * horizontal /
                (2 * (distance * Math.tan(angle) - H_TARGET)));
    }

    public double calculateHprime(double launchSpeed,double distance){
        double angle = Math.toRadians(MAX_ANGLE);
        double time = distance / (launchSpeed * Math.cos(angle));
        return distance * Math.tan(angle) - gravitationalAccel * time * time / 2;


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
        double currentRPM = getRpm();

        double feedForward = (kV * goalRPM) + kS;
        double error = goalRPM - currentRPM;
        double feedBack = error * kP;

        double power = feedForward + feedBack;

        power = Math.max(0,Math.min(1,power));

        Shooter_Motor1.setPower(power);
        Shooter_Motor2.setPower(power);
    }
    public void setRpm(double goalRPM, boolean PID){
        double currentRPM = getRpm();

        double power = goalRPM;

        power = Math.max(0,Math.min(1,power));

        Shooter_Motor1.setPower(power);
        Shooter_Motor2.setPower(power);
    }

    public void stopFlywheel(){
        targetFlyWheelRPM = 0;
        Shooter_Motor1.setPower(0);
        Shooter_Motor2.setPower(0);

    }

    public void requestShoot(){
        ShootRequested = true;
    }


    public void onShootCompleted(){
        Robot.ballQueue.pollFirst();
        feedStarted = false;
        if(ShootRequested && !Robot.ballQueue.isEmpty()){
            state = ShooterState.CALCULATING;
        }else{
            ShootRequested = false;
            stopFlywheel();
            state = ShooterState.IDLE;
        }
    }


    public double angleToServoPos(double angle) {

        if (!Double.isFinite(angle) ||
                angle < MIN_ANGLE ||
                angle > MAX_ANGLE) {
            return Double.NaN;
        }

        if (!Double.isFinite(SERVO_AT_MIN_ANGLE) ||
                !Double.isFinite(SERVO_AT_MAX_ANGLE) ||
                SERVO_AT_MIN_ANGLE <= SERVO_AT_MAX_ANGLE ||
                SERVO_AT_MIN_ANGLE > 0.724 ||
                SERVO_AT_MAX_ANGLE < 0.440) {
            return Double.NaN;
        }

        double fraction = (angle - MIN_ANGLE)
                / (MAX_ANGLE - MIN_ANGLE);

        return SERVO_AT_MIN_ANGLE
                + fraction * (SERVO_AT_MAX_ANGLE - SERVO_AT_MIN_ANGLE);
    }


}
