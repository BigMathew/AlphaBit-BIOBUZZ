package org.firstinspires.ftc.teamcode.drive.OpMode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.drive.Robot;
import org.firstinspires.ftc.teamcode.drive.Subsystems.Drive;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class BioBuzz_TeleOp extends LinearOpMode {

    public Follower follower;

    Robot robot;

    @Override
    public void runOpMode() throws InterruptedException {

        follower = Constants.create(hardwareMap);

        robot = new Robot(hardwareMap,follower,gamepad1);

        while (opModeInInit()){

        }

        waitForStart();

        while (opModeIsActive()){
            robot.drive.run();

            telemetry.addData("X position", robot.drive.x_position);
            telemetry.addData("Y position", robot.drive.y_position);
            telemetry.addData("Heading","%.1f°", robot.drive.headingAngle);
        }
    }

}
