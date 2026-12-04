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

    public Robot(HardwareMap hwmap, Follower follower, Gamepad gamepad1){
        drive = new Drive(follower, gamepad1);
        shooter = new Shooter(hwmap);
        intake = new IntakeSystem(hwmap);
    }

    public Robot(HardwareMap hwmap, Follower follower){
        this(hwmap, follower, null);
    }

    public void run(){
        if (drive != null) {
            drive.run();
        }
        if (shooter != null) {
            shooter.updateFlyWheel();
        }
    }
}
