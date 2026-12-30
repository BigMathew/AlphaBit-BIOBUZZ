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


    private FieldTargets.Alliance alliance;

    private boolean feedActive = false;
    private boolean feedReversing = false;
    private final ElapsedTime reverseTimer = new ElapsedTime();

    private boolean rejectionStarted = false;
    private final ElapsedTime rejectionTimer = new ElapsedTime();
    private static double REJECTION_TIME = 0;//todo need to set the timeout

    public void setAlliance(FieldTargets.Alliance alliance){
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
        //turret.turretServoInit();
        intake.initIntakeServos();
    }

    public enum RobotState {
        IDLE,
        INTAKING,
        SHOOTING,
        REJECTING,
    }
    private RobotState state = RobotState.IDLE;


    public static final Deque<FieldTargets.BallColor> ballQueue = new ArrayDeque<>();
    private static int MAX_BALLS = 4;

    public int getBallCount(){
        return  ballQueue.size();
    }

    public void run(){
        drive.run();

        target = FieldTargets.getBasket(alliance,getTargetBasket());

        turret.aimAt(
                drive.getPose().x(),
                drive.getPose().y(),
                Math.toDegrees(drive.getPose().heading()),
                target
        );

        shooter.setDistance(getTargetDistance() * 0.0254); // Pedro inches to metres

        intake.update();
        shooter.update();
        intake.graphSensors();

        if(intake.isRejectionRequested() && (state == RobotState.INTAKING || state == RobotState.IDLE) && shooter.canInterupt()){
            beginRejection();
        }

        coordinateShooting();
        coordinateRejection();

        //region intake
        boolean intakePressed = gamepad.leftTriggerWasPressed();

        if(intakePressed && getBallCount()<4 && state == RobotState.IDLE){
            intake.Intake();
            state = RobotState.INTAKING;
        }else if (state == RobotState.INTAKING &&
                (intakePressed || getBallCount() >= 4)){

            intake.stopIntake();
            state = RobotState.IDLE;
        }
        //endregion

        //region ramp
        if(gamepad.leftBumperWasPressed()){
            intake.toggleRamp();
        }
        //endregion

        if(gamepad.rightTriggerWasPressed() && (state == RobotState.IDLE || state == RobotState.INTAKING)){
            if(getBallCount()>0){
                intake.stopIntake();
                shooter.requestShoot();
                state = RobotState.SHOOTING;
            }
        }

        //region temporary debug buttons

        if(gamepad.dpadLeftWasPressed()){
            ballQueue.clear();
        }
        if(gamepad.rightBumperWasPressed()){
            shooter.setRpm(1,false);
        }else if(gamepad.rightBumperWasReleased()){
            shooter.setRpm(0,false);
        }

        if(gamepad.dpadDownWasPressed()){
            drive.setPose(132,62,180);
        }
        //endregion
    }

    private void coordinateShooting() {

        if (state != RobotState.SHOOTING) {
            return;
        }

        Shooter.ShooterState shooterState = shooter.getState();

        if(feedActive &&
                shooterState != Shooter.ShooterState.FEEDING &&
                shooterState != Shooter.ShooterState.VERIFYING_SHOT){

            intake.stopFeeding();
            feedActive = false;
            feedReversing = false;
        }

        if(intake.isRejectionRequested() && shooter.canInterupt() && !feedActive){
            shooter.cancelShooting();
            intake.stopFeeding();

           beginRejection();
            return;
        }

        switch (shooterState) {

            case IDLE:

                intake.stopFeeding();
                shooter.stopFlywheel();
                feedActive = false;
                state = RobotState.IDLE;
                break;

            case FEEDING:

                if(!feedActive){

                    feedActive = true;

                    if(getBallCount() == 1){

                        intake.reverseBeforeFeed();

                        reverseTimer.reset();
                        feedReversing = true;

                    }else{

                        feedReversing = false;
                        intake.Feed();
                        shooter.onFeedStarted();
                    }
                }

                if(feedReversing &&
                        reverseTimer.milliseconds() >=
                                IntakeSystem.FEED_REVERSE_TIME){

                    feedReversing = false;

                    intake.Feed();
                    shooter.onFeedStarted();
                }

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
        boolean intakeClear = intake.isIntakeClear();

        boolean timerExpired = rejectionTimer.seconds() >=REJECTION_TIME;

        if(validBallDetected || intakeClear){
            intake.stopIntake();
            intake.clearRejectionRequested();
            rejectionStarted = false;
            state = RobotState.IDLE;
            return;
        }

    }
    public FieldTargets.Basket getTargetBasket(){ // Chose Whether
        if(drive.getPose().y() >72){
            return FieldTargets.Basket.TOP;
        }else{
            return  FieldTargets.Basket.BOTTOM;
        }
    }
}
