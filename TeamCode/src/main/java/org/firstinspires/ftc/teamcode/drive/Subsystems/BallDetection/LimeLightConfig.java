package org.firstinspires.ftc.teamcode.drive.Subsystems.BallDetection;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.drive.Robot;
import org.firstinspires.ftc.teamcode.drive.Subsystems.IntakeSystem;

@Configurable
public class LimeLightConfig {
    public static Limelight3A limelight;
    Pose3D botPose;
    public IntakeSystem intakeSystem;

    public static double Kp = 0.025;
    public static double MAX_TURN_SPEED = 0.35;
    public static double MAX_FORWARD_SPEED = 0.28;
    public static double SEARCH_TURN_SPEED = 0.15;

    public static double MAX_SEARCH_TIME = 3.0;

    public static double DISTANCE_TRESHHOLD = 35.5;

    public enum TrackingState{
        IDLE,
        SEARCHING,
        TRACKING,
        INTAKING,
        TIMED_OUT
    }
    private TrackingState state = TrackingState.IDLE;

    private final ElapsedTime searchTimer = new ElapsedTime();
    private double searchDirection = 1;

    public void init(HardwareMap hardwareMap, IntakeSystem intakeSystem){
        this.intakeSystem = intakeSystem;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(150);
        limelight.start();
    }

    public void init(HardwareMap hardwareMap, Robot robot){
        init(hardwareMap, robot != null ? robot.intake : null);
    }

    public void init(HardwareMap hardwareMap){
        init(hardwareMap, new IntakeSystem(hardwareMap));
    }

    public LLResult getLLResult(){
        return limelight.getLatestResult();
    }

    public TrackingState getState(){
        return state;
    }

    public void startBallSearch(){
        limelight.pipelineSwitch(1);

        searchTimer.reset();

        searchDirection = 1;
        state = TrackingState.SEARCHING;
    }

    public void rotateToFindBall(Follower follower){
        if (follower != null) {
            follower.manual(0, 0, SEARCH_TURN_SPEED * searchDirection);
        }
    }

    public void goTowardsBall(Follower follower){
        if(state == TrackingState.IDLE || state == TrackingState.TIMED_OUT){
            return;
        }

        LLResult llResult = limelight.getLatestResult();
        boolean ballVisible = llResult != null && llResult.isValid()
                && llResult.getStaleness() < 200 && llResult.getPipelineIndex() == 1;

        double intakeDistance = intakeSystem != null ? intakeSystem.distanceIntakeSensor : 0.0;

        boolean ballInIntake = intakeDistance > 0 && intakeDistance < DISTANCE_TRESHHOLD;

        if(ballInIntake && (ballVisible || state == TrackingState.TRACKING || state == TrackingState.INTAKING)){
            state = TrackingState.INTAKING;
            if (intakeSystem != null) {
                intakeSystem.Intake();
            }
            if (follower != null) {
                follower.manual(MAX_FORWARD_SPEED, 0, 0);
            }
            return;
        }

        if(state == TrackingState.INTAKING){
            if (intakeSystem != null) {
                intakeSystem.stopIntake();
            }
            startBallSearch();
            rotateToFindBall(follower);
            return;
        }

        //TODO in timp ce merg spre bila sa dau la intake constant ca nu stiu cand sa il activez bazat doar pe senzori
        if(ballVisible){
            state = TrackingState.TRACKING;
            searchTimer.reset();

            double tx = llResult.getTx();

            double turn = Range.clip(tx * Kp, -MAX_TURN_SPEED, MAX_TURN_SPEED);
            double forward = MAX_FORWARD_SPEED;

            if(Math.abs(tx) > 12){
                forward = MAX_FORWARD_SPEED / 2;
            }

            if(Math.abs(tx) < 1.5){
                turn = 0;
            } else {
                searchDirection = Math.signum(tx);
            }
            if (intakeSystem != null) {
                intakeSystem.stopIntake();
            }

            if (follower != null) {
                follower.manual(forward, 0, turn);
            }

        } else {
            if (intakeSystem != null) {
                intakeSystem.stopIntake();
            }
            state = TrackingState.SEARCHING;

            if(searchTimer.seconds() > MAX_SEARCH_TIME){
                if (follower != null) {
                    follower.manual(0, 0, 0);
                }
                state = TrackingState.TIMED_OUT;
            } else {
                rotateToFindBall(follower);
            }

        }
    }

    public void stopTracking(Follower follower) {
        if (follower != null) {
            follower.manual(0, 0, 0);
        }
        if (intakeSystem != null) {
            intakeSystem.stopIntake();
        }
        state = TrackingState.IDLE;
    }
}
