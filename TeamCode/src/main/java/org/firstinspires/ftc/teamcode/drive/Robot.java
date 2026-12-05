package org.firstinspires.ftc.teamcode.drive;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.drive.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.drive.Subsystems.IntakeSystem;
import org.firstinspires.ftc.teamcode.drive.Subsystems.Shooter;

public class Robot {

    public Drive drive;
    public Shooter shooter;
    public IntakeSystem intake;
    Gamepad gamepad;

    public Robot(HardwareMap hwmap, Follower follower, Gamepad gamepad1){
        drive = new Drive(follower, gamepad1);
        shooter = new Shooter(hwmap);
        intake = new IntakeSystem(hwmap);
        this.gamepad = gamepad1;
    }

    public Robot(HardwareMap hwmap, Follower follower){
        this(hwmap, follower, null);
    }

    int ballCount;

    public void run(){
        drive.run();
        shooter.updateFlyWheel();
        intake.update();

        int ballCountChange = intake.consumeBallCountChange() - shooter.consumeBallCountChange();

        ballCount = Math.max(0,Math.min(4,ballCount+ballCountChange));

        if(gamepad.aWasPressed() && ballCount<4 ){
            intake.Intake();
        }
        if(gamepad.aWasReleased() || ballCount >= 4){
            intake.stopIntake();
        }//TODO make sure that shooter can still use the intake motors

    }
}
