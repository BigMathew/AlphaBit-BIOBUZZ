package org.firstinspires.ftc.teamcode.drive.Testing;

import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Reads only the Pinpoint; no drivetrain or mechanisms are powered. */
@TeleOp(name = "[TEST] Pedro Localization Check", group = "Testing")
public class LocalizationCheck extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        PinpointLocalizer localizer;
        try {
            localizer = Constants.createLocalizer(hardwareMap);
        } catch (RuntimeException e) {
            RobotLog.ee("Pedro", e, "Pinpoint initialization failed");
            while (!isStopRequested()) {
                telemetry.addLine("Pinpoint initialization failed. Check the active robot configuration and I2C wiring.");
                telemetry.addData("Error", e.getMessage());
                telemetry.update();
                sleep(100);
            }
            return;
        }

        telemetry.addLine("Keep the robot still during calibration. Press START, then push it by hand.");
        telemetry.addLine("Setup offsets/directions must be measured using Pinpoint Tuner.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        localizer.setPose(Pose.zero());
        while (opModeIsActive()) {
            localizer.update();
            Pose pose = localizer.pose();
            telemetry.addData("X (inches)", pose.x());
            telemetry.addData("Y (inches)", pose.y());
            telemetry.addData("Heading (degrees)", Math.toDegrees(pose.heading()));
            telemetry.update();
            sleep(20);
        }
    }
}
