package org.firstinspires.ftc.teamcode.drive.Subsystems;

import static org.firstinspires.ftc.teamcode.drive.ConstantValues.VELOCITY_TRESHOLD;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

public class Drive {
    public Gamepad gamepad;
    public Follower follower;

    public double x_position;
    //todo try to fix the heading problem if i go forward the chassis tends to drift
    public double y_position;
    public double headingAngle;
    public double robotVelocity;
    public boolean robotStationary;

    public Drive(Follower follower, Gamepad gamepad){
        this.gamepad = gamepad;
        this.follower = follower;
    }

    public Drive(Follower follower){
        this(follower, null);
    }

    public void run(){
        if (gamepad != null) {

            ///field centric
//            double forward = -gamepad.left_stick_y;
//            double lateral = gamepad.left_stick_x;
//            double turn = gamepad.right_stick_x;
//            DrivePowers powers = ManualDrive.fieldCentric(
//                    -gamepad.left_stick_y,
//                    gamepad.left_stick_x,
//                    gamepad.right_stick_x,
//                    follower.pose().heading()
//            );

//            follower.manual(powers);

            ///Robot centric
            ManualDrive.driveOrHold(
                    follower,
                    -gamepad.left_stick_y,
                    -gamepad.left_stick_x,
                    -gamepad.right_stick_x
            );

        }

        if (follower != null && follower.pose() != null) {
            follower.update();

            headingAngle = Math.toDegrees(follower.pose().heading());//rad
            headingAngle = (headingAngle % 360 + 360) % 360;//deg

            x_position = follower.pose().x();
            y_position = follower.pose().y();

            if (follower.velocity() != null) {
                robotVelocity = Math.abs(follower.velocity().vx) + Math.abs(follower.velocity().vy);
                robotStationary = robotVelocity < VELOCITY_TRESHOLD;
            }
        }
    }

    public Pose getPose() {
        return follower != null ? follower.pose() : null;
    }
    public void setPose(double x, double y, double headingDeg){
        follower.setPose(new Pose(x,y,Math.toRadians(headingDeg)));
    }

}
