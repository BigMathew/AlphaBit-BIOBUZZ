package org.firstinspires.ftc.teamcode.drive.OpMode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.drive.FieldTargets;
import org.firstinspires.ftc.teamcode.drive.Robot;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "[COMP] Main TeleOp", group = "Competition")
public class BioBuzz_TeleOp extends LinearOpMode {

    public Follower follower;

    Robot robot;

    FieldTargets.Alliance selectedAlliance = FieldTargets.Alliance.BLUE;
    @Override
    public void runOpMode() throws InterruptedException {

        follower = Constants.create(hardwareMap);

        robot = new Robot(hardwareMap,follower,gamepad1);

        while (opModeInInit()){
            robot.initServos();
            if(gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()){
                selectedAlliance = FieldTargets.Alliance.RED;
            }else if(gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()){
                selectedAlliance = FieldTargets.Alliance.BLUE;
            }
            telemetry.addData("Alliance", selectedAlliance == FieldTargets.Alliance.RED ? "Red alliance" : "Blue alliance");
            telemetry.addLine("DPad Left: Red | DPad Right: Blue");
            telemetry.update();

        }
        robot.setAlliance(selectedAlliance);

        waitForStart();

        while (opModeIsActive()){
            robot.run();

            telemetry.addData("X position", robot.drive.x_position);
            telemetry.addData("Y position", robot.drive.y_position);
            telemetry.addData("Heading","%.1f°", robot.drive.headingAngle);

            telemetry.addData("Red", robot.intake.red);
            telemetry.addData("Green", robot.intake.green);
            telemetry.addData("Blue", robot.intake.blue);

            telemetry.addData("Distance", robot.intake.distanceIntakeSensor);
            telemetry.addData("Detected Ball", robot.intake.getDetectedBall());

            telemetry.addData("Ball Count", robot.getBallCount());
            telemetry.addData("Ball Queue", Robot.ballQueue);
            telemetry.addData("Next Ball", Robot.ballQueue.peekFirst());

            telemetry.addData("Rejection", robot.intake.isRejectionRequested());

            telemetry.update();
        }
    }

}
