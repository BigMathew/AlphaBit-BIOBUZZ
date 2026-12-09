package org.firstinspires.ftc.teamcode.drive;

import android.graphics.Point;

import com.pedropathing.follower.Follower;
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

    FieldTragets.Basket basket;
    Point target;

    public Robot(HardwareMap hwmap, Follower follower, Gamepad gamepad1){
        drive = new Drive(follower, gamepad1);
        shooter = new Shooter(hwmap);
        intake = new IntakeSystem(hwmap);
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

    public void setAlliance(FieldTragets.Alliance alliance){
        this.alliance = alliance;
    }

    public enum RobotState {
        IDLE,
        INTAKING,
        SHOOTING,
    }
    private RobotState state = RobotState.IDLE;


    public static final Deque<FieldTragets.BallColor> ballQueue = new ArrayDeque<>();
    private static int MAX_BALLS = 4;
    int ballCount;
    public int getBallCount(){
        return  ballQueue.size();
    }

    public void run(){
        drive.run();

        basket = getTargetBasket();
        target = FieldTragets.getBasket(alliance,basket);

        turret.aimAt(
                drive.getPose().x(),
                drive.getPose().y(),
                Math.toDegrees(drive.getPose().heading()),
                target
        );
        shooter.update();
        intake.update();


        int ballCountChange = intake.consumeBallCountChange() - shooter.consumeBallCountChange();

        ballCount = Math.max(0,Math.min(4,ballCount+ballCountChange));

        if(gamepad.leftTriggerWasPressed() && ballCount<4 && state == RobotState.IDLE){
            intake.Intake();
            state = RobotState.INTAKING;
        }
        if((gamepad.leftTriggerWasPressed() && state == RobotState.INTAKING) || ballCount >= 4){
            intake.stopIntake();
            state = RobotState.IDLE;
        }

        if(gamepad.leftBumperWasPressed()){
            intake.toggleRamp();
        }

        if(gamepad.rightTriggerWasPressed() && state != RobotState.SHOOTING){
            if(ballCount>0){
                intake.stopIntake();
                shooter.vrSaTrag = true;
            }else{
                shooter.vrSaTrag = false;
            }
        }

    }

    public FieldTragets.Basket getTargetBasket(){
        if(drive.getPose().y() >72){
            return FieldTragets.Basket.TOP;
        }else{
            return  FieldTragets.Basket.BOTTOM;
        }
    }
}
