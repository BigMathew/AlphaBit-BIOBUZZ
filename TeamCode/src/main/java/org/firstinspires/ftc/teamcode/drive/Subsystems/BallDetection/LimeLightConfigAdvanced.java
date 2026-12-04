package org.firstinspires.ftc.teamcode.drive.Subsystems.BallDetection;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.drive.Robot;

import java.util.ArrayList;

@Configurable
public class LimeLightConfigAdvanced {
    public static Limelight3A limelight;
    Pose3D botPose;
    Follower follower;

    static double cameraH = 25.093596; //cm
    static double cameraForwardOffset = 18.243467; //cm
    static double cameraLateralOffset = 0; //cm
    double razaPollen = 3.68500; //cm
    static double beta = 1.30899694; //rad

    public static final double CM_TO_INCHES = 1.0/2.54;

    public static class BallPosition{
        public double x;
        public double y;
        public double distance;
        public double forward;
        public double lateral;

        public BallPosition(double x, double y, double distance, double forward, double lateral){
            this.x = x;
            this.y = y;
            this.distance = distance;
            this.forward = forward;
            this.lateral = lateral;
        }
    }

    public void init(HardwareMap hardwareMap, Follower follower){
        this.follower = follower;

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(2);
        limelight.setPollRateHz(150);
        limelight.start();
    }

    public void init(HardwareMap hardwareMap, Robot robot){
        init(hardwareMap, robot != null && robot.drive != null ? robot.drive.follower : null);
    }

    public LLResult getLLResult(){
        return limelight.getLatestResult();
    }

    public ArrayList<BallPosition> getBallPositions(){
        ArrayList<BallPosition> balls = new ArrayList<>();

        LLResult llResult = limelight.getLatestResult();

        if(llResult == null || !llResult.isValid() || llResult.getStaleness() > 200 || llResult.getPipelineIndex() != 2){
            return null;
        }

        for(LLResultTypes.ColorResult c : llResult.getColorResults()){
            double tx = Math.toRadians(c.getTargetXDegrees());
            double ty = Math.toRadians(c.getTargetYDegrees());

            double height  = cameraH - razaPollen;
            double numitor = Math.sin(beta) - Math.tan(ty) * Math.cos(beta);

            if (height <= 0 || numitor <= 0.001) {
                continue;
            }

            double df = height / Math.tan(beta - ty);
            double dl = height * Math.tan(tx) / numitor;

            double forward = (df+cameraForwardOffset) * CM_TO_INCHES;
            double lateral = (dl+cameraLateralOffset) * CM_TO_INCHES;

            double robotX = follower != null && follower.pose() != null ? follower.pose().x() : 0;
            double robotY = follower != null && follower.pose() != null ? follower.pose().y() : 0;
            double robotHeading = follower != null && follower.pose() != null ? follower.pose().heading() : 0;

            double ballX = robotX
                    + forward * Math.cos(robotHeading)
                    + lateral * Math.sin(robotHeading);

            double ballY = robotY
                    + forward * Math.sin(robotHeading)
                    - lateral * Math.cos(robotHeading);

            double distance = Math.hypot(forward, lateral);

            balls.add(new BallPosition(ballX,ballY,distance,forward,lateral));

        }
        return balls;
    }
}
