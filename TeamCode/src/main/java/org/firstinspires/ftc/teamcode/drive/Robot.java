package org.firstinspires.ftc.teamcode.drive;

import android.graphics.Point;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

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

    public void setAlliance(FieldTragets.Alliance alliance){
        this.alliance = alliance;
    }

    public double getTargetDistance(){
        Pose pose = drive.getPose();
        return Math.hypot(
                target.x - pose.x(),
                target.y - pose.y()
        );
    }

    public enum RobotState {
        IDLE,
        INTAKING,
        SHOOTING,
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
        shooter.update();
        coordinateShooting();
        intake.update();

        //<-----Intake----->

        if(gamepad.leftTriggerWasPressed() && getBallCount()<4 && state == RobotState.IDLE){
            intake.Intake();
            state = RobotState.INTAKING;
        }
        if (state == RobotState.INTAKING &&
                (gamepad.leftTriggerWasPressed() || getBallCount() >= 4)) {

            intake.stopIntake();
            state = RobotState.IDLE;
        }
        //<---------------->

        //<-----Ramp----->
        if(gamepad.leftBumperWasPressed()){
            intake.toggleRamp();
        }
        //<-------------->

        if(gamepad.rightTriggerWasPressed() && state != RobotState.SHOOTING){
            if(getBallCount()>0){
                intake.stopIntake();
                shooter.ShootRequested = true;
            }else{
                shooter.ShootRequested = false;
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
    public FieldTragets.Basket getTargetBasket(){ // Chose Whether
        if(drive.getPose().y() >72){
            return FieldTragets.Basket.TOP;
        }else{
            return  FieldTragets.Basket.BOTTOM;
        }
    }
}
