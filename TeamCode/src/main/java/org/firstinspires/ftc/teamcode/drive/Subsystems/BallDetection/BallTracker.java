package org.firstinspires.ftc.teamcode.drive.Subsystems.BallDetection;

import java.util.ArrayList;

public class BallTracker {

    public ArrayList<LimeLightConfigAdvanced.BallPosition> balls = new ArrayList<>();

    public static double SAME_BALL_DISTANCE = 0.5; // inches

    public void update(LimeLightConfigAdvanced.BallPosition detected){
        if(detected == null){
            return;
        }

        for(LimeLightConfigAdvanced.BallPosition ball : balls){
            double distance = Math.pow(ball.x - detected.x,2) +
                    Math.pow(ball.y - detected.y,2);

            if(distance < SAME_BALL_DISTANCE*SAME_BALL_DISTANCE){
                ball.x = detected.x;
                ball.y = detected.y;
                return;
            }
        }

        balls.add(detected);
    }

    public LimeLightConfigAdvanced.BallPosition getClosestBall(double robotX,double robotY){

        LimeLightConfigAdvanced.BallPosition closest = null;
        double minDistance = Double.MAX_VALUE;
        for(LimeLightConfigAdvanced.BallPosition ball : balls){

            double distance = Math.pow(ball.x - robotX,2) +
                    Math.pow(ball.y - robotY,2);

            if(distance < minDistance){
                minDistance = distance;
                closest = ball;
            }
        }

        return closest;
    }
    public void removeBall(LimeLightConfigAdvanced.BallPosition ball){
        balls.remove(ball);
    }

}
