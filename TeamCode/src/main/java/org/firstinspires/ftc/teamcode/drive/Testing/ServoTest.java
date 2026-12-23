package org.firstinspires.ftc.teamcode.drive.Testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * TeleOp OpMode for testing and resetting a Servo position.
 * Allows setting servo position to 0.0 with a button press, incrementing/decrementing
 * position with DPad buttons, and displaying telemetry feedback.
 */

@TeleOp(name = "[TEST] Servo Test", group = "Testing")
@Config
public class ServoTest extends LinearOpMode {

    // Configurable servo hardware map name
    public static String SERVO_NAME = "Hood_Servo";

    // Step size increments for fine and coarse adjustments
    public static double INCREMENT_SMALL = 0.001;
    public static double INCREMENT_LARGE = 0.01;
    public static double MAX_POS;
    public static double MIN_POS;
    public static double INIT_POS;

    private Servo servo;
    private double currentPosition = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize servo hardware from configuration
        try {
            servo = hardwareMap.get(Servo.class, SERVO_NAME);
        } catch (Exception e) {
            telemetry.addData("Warning", "Could not find servo named '%s' in hardware map.", SERVO_NAME);
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Servo Name", SERVO_NAME);
        telemetry.addLine("Press START on Gamepad to begin.");
        telemetry.update();

        waitForStart();

        // Automatically set position to 0 upon start
        //currentPosition = 0.0;
        if (servo != null) {
            servo.setPosition(currentPosition);
        }

        while (opModeIsActive()) {
            // Button A: Reset position to 0.0
            if (gamepad1.aWasPressed()) {
                currentPosition = 0.0;
            }

            // Button X: Set position to 0.5 (midpoint)
            if (gamepad1.xWasPressed()) {
                currentPosition = 0.5;
            }

            // Button Y: Set position to 1.0 (max)
            if (gamepad1.yWasPressed()) {
                currentPosition = 1.0;
            }

            // DPad Up: Fine increment (+0.01)
            if (gamepad1.dpadUpWasPressed()) {
                currentPosition += INCREMENT_SMALL;
            }

            // DPad Down: Fine decrement (-0.01)
            if (gamepad1.dpadDownWasPressed()) {
                currentPosition -= INCREMENT_SMALL;
            }

            // DPad Right: Coarse increment (+0.05)
            if (gamepad1.dpadRightWasPressed()) {
                currentPosition += INCREMENT_LARGE;
            }

            // DPad Left: Coarse decrement (-0.05)
            if (gamepad1.dpadLeftWasPressed()) {
                currentPosition -= INCREMENT_LARGE;
            }
            //Right Stick: Set pos To max pos
            if(gamepad1.rightStickButtonWasPressed()){
                currentPosition = MAX_POS;
            }
            //Left Stick: Set pos to min pos
            if(gamepad1.leftStickButtonWasPressed()){
                currentPosition = MIN_POS;
            }
            //Touchpad: Set pos to init pos
            if(gamepad1.touchpadWasPressed()){
                currentPosition = INIT_POS;
            }

            // Clamp position between 0.0 and 1.0
            currentPosition = Math.max(0.0, Math.min(1.0, currentPosition));

            // Apply position to servo
            if (servo != null) {
                servo.setPosition(currentPosition);
            }

            // Telemetry feedback
            telemetry.addData("--- Servo Info ---", "");
            telemetry.addData("Servo Name", SERVO_NAME);
            telemetry.addData("Target Position", "%.3f", currentPosition);
            if (servo != null) {
                telemetry.addData("Hardware Position", "%.3f", servo.getPosition());
                telemetry.addData("Direction", servo.getDirection());
            } else {
                telemetry.addData("Status", "Servo NOT FOUND! Check hardware map configuration.");
            }

            telemetry.addLine();
            telemetry.addData("--- Controls ---", "");
            telemetry.addLine("A: Reset Position to 0.0");
            telemetry.addLine("X: Set Position to 0.5");
            telemetry.addLine("Y: Set Position to 1.0");
            telemetry.addLine("DPad Up/Down: Adjust +/- " + INCREMENT_SMALL);
            telemetry.addLine("DPad Right/Left: Adjust +/- " + INCREMENT_LARGE);
            telemetry.addLine("Right Stick to set servo pos to max configured position " + MAX_POS);
            telemetry.addLine("Right Stick to set servo pos to min configured position " + MIN_POS);
            telemetry.addLine("Right Stick to set servo pos to init configured position " + INIT_POS);
            telemetry.update();
        }
    }
}
