package org.firstinspires.ftc.teamcode.drive;

import android.graphics.Point;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.drive.Subsystems.IntakeSystem;
import org.firstinspires.ftc.teamcode.drive.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.drive.Subsystems.Turret;

import java.util.ArrayDeque;
import java.util.Deque;

public class Robot {

    public Drive drive;
    public Shooter shooter;
    public IntakeSystem intake;
    public Turret turret;
    Gamepad gamepad;

    Point target;

    public Robot(HardwareMap hwmap, Follower follower, Gamepad gamepad1){
        drive = new Drive(follower, gamepad1);
        shooter = new Shooter(hwmap);
        intake = new IntakeSystem(hwmap);
        turret = new Turret(hwmap);
        this.gamepad = gamepad1;
    }

    public Robot(HardwareMap hwmap, Follower follower){
        this(hwmap, follower, null);
    }


    private FieldTragets.Alliance alliance;

    public static double RED_ARGB = 0;
    public static double BLUE_ARGB = 1;
    public static double ALLIANCE_ARGB;
    public static double YELLOW_ARGB = 2;
    private boolean feedActive = false;

    private boolean rejectionStarted = false;
    private final ElapsedTime rejectionTimer = new ElapsedTime();
    private static double REJECTION_TIME = 0;//todo need to set the timeout

    public void setAlliance(FieldTragets.Alliance alliance){
        this.alliance = alliance;
        intake.setAlliance(alliance);
    }

    public double getTargetDistance(){
        Pose pose = drive.getPose();
        return Math.hypot(
                target.x - pose.x(),
                target.y - pose.y()
        );
    }

    public void initServos(){
        turret.turretServoInit();
        intake.initIntakeServos();
    }

    public enum RobotState {
        IDLE,
        INTAKING,
        SHOOTING,
        REJECTING,
        FAULT
    }
    private RobotState state = RobotState.IDLE;


    public static final Deque<FieldTragets.BallColor> ballQueue = new ArrayDeque<>();
    private static int MAX_BALLS = 4;
    public int getBallCount(){
        return  ballQueue.size();
    }

    public void run(){
        drive.run();

        target = FieldTragets.getBasket(alliance,getTargetBasket());

        turret.aimAt(
                drive.getPose().x(),
                drive.getPose().y(),
                Math.toDegrees(drive.getPose().heading()),
                target
        );

        shooter.setDistance(getTargetDistance());

        intake.update();
        shooter.update();

        if(intake.isRejectionRequested() && (state == RobotState.INTAKING || state == RobotState.IDLE) && shooter.canInterupt()){
            beginRejection();
        }

        coordinateShooting();
        coordinateRejection();

        //<-----Intake----->
        boolean intakePressed = gamepad.leftTriggerWasPressed();

        if(intakePressed && getBallCount()<4 && state == RobotState.IDLE){
            intake.Intake();
            state = RobotState.INTAKING;
        }else if (state == RobotState.INTAKING &&
                (intakePressed || getBallCount() >= 4)){

            intake.stopIntake();
            state = RobotState.IDLE;
        }
        //<---------------->

        //<-----Ramp----->
        if(gamepad.leftBumperWasPressed()){
            intake.toggleRamp();
        }
        //<-------------->

        if(gamepad.rightTriggerWasPressed() && (state == RobotState.IDLE || state == RobotState.INTAKING)){
            if(getBallCount()>0){
                intake.stopIntake();
                shooter.requestShoot();
                state = RobotState.SHOOTING;
            }
        }

    }

    private void coordinateShooting() {

        if (state != RobotState.SHOOTING) {
            return;
        }

        Shooter.ShooterState shooterState = shooter.getState();

        if (feedActive &&
                shooterState != Shooter.ShooterState.FEEDING) {

            intake.stopFeeding();
            feedActive = false;
        }

        if(intake.isRejectionRequested() && shooter.canInterupt() && !feedActive){
            shooter.cancelShooting();
            intake.stopFeeding();

           beginRejection();
            return;
        }

        switch (shooterState) {

            case IDLE:
                if (ballQueue.isEmpty()) {
                    shooter.stopFlywheel();
                    state = RobotState.IDLE;
                } else {
                    shooter.requestShoot();
                }
                break;

            case FEEDING:
                if (!feedActive) {
                    intake.Feed();
                    feedActive = true;
                    shooter.onFeedStarted();
                }
                break;

            case FAULT:
                intake.stopFeeding();
                shooter.stopFlywheel();
                feedActive = false;
                state = RobotState.FAULT;
                break;

            default:
                break;
        }
    }
    void beginRejection(){
        shooter.cancelShooting();
        intake.stopFeeding();

        feedActive = false;
        rejectionStarted = false;

        rejectionTimer.reset();
        state = RobotState.REJECTING;
    }


    private void coordinateRejection(){
        if(state != RobotState.REJECTING){
            return;
        }

        if(!rejectionStarted){
            intake.Outtake();

            rejectionStarted = true;
            rejectionTimer.reset();
            return;
        }
        boolean validBallDetected = intake.hasValidBallAtIntake();

        boolean timerExpired = rejectionTimer.seconds() >=REJECTION_TIME;

        if(validBallDetected || timerExpired){
            intake.stopIntake();
            rejectionStarted = false;
            if(validBallDetected ||intake.isIntakeClear()){
                intake.clearRejectionRequested();
                state = RobotState.IDLE;
            }
        }


    }
    public FieldTragets.Basket getTargetBasket(){ // Chose Whether
        if(drive.getPose().y() >72){
            return FieldTragets.Basket.TOP;
        }else{
            return  FieldTragets.Basket.BOTTOM;
        }
    }
}
