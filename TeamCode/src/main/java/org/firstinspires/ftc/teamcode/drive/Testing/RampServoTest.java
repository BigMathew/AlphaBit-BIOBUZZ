package org.firstinspires.ftc.teamcode.drive.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.drive.ConstantValues;
import org.firstinspires.ftc.teamcode.drive.Subsystems.IntakeSystem;

@TeleOp(name = "[TEST] Ramp Servos", group = "Testing")
public class RampServoTest extends LinearOpMode {
    private enum Mode { LEFT, RIGHT, BOTH }

    // Limit independent adjustments on the shared ramp linkage.
    private static final double MAX_OFFSET = 0.020;

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, "RampServoLeft");
        Servo right = hardwareMap.get(Servo.class, "RampServoRight");
        left.setDirection(Servo.Direction.FORWARD);
        // Match IntakeSystem: equal logical increments produce mirrored motion.
        right.setDirection(Servo.Direction.REVERSE);

        //double up = ConstantValues.RAMP_UP_POSITION;
        //double down = ConstantValues.RAMP_DOWN_POSITION;
        double min = Math.min(0, 1);
        double max = Math.max(1, 0);
        double leftPos = Range.clip(IntakeSystem.INIT_LEFT_RAMP_SERVO_POSITION, min, max);
        double rightPos = Range.clip(IntakeSystem.INIT_RIGHT_RAMP_SERVO_POSITION,
                Math.max(min, leftPos - MAX_OFFSET), Math.min(max, leftPos + MAX_OFFSET));
        Mode mode = Mode.BOTH;
        boolean live = false;

        telemetry.addLine("START enters preview. Press Y to apply both targets.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) mode = Mode.LEFT;
            if (gamepad1.bWasPressed()) mode = Mode.RIGHT;
            if (gamepad1.aWasPressed()) mode = Mode.BOTH;

            double step = 0;
            if (gamepad1.dpadUpWasPressed()) step += 0.001;
            if (gamepad1.dpadDownWasPressed()) step -= 0.001;
            if (gamepad1.dpadRightWasPressed()) step += 0.010;
            if (gamepad1.dpadLeftWasPressed()) step -= 0.010;

            if (step != 0) {
                if (mode == Mode.LEFT) {
                    leftPos = Range.clip(leftPos + step, Math.max(min, rightPos - MAX_OFFSET),
                            Math.min(max, rightPos + MAX_OFFSET));
                } else if (mode == Mode.RIGHT) {
                    rightPos = Range.clip(rightPos + step, Math.max(min, leftPos - MAX_OFFSET),
                            Math.min(max, leftPos + MAX_OFFSET));
                } else {
                    // Stop both at the first limit to keep the calibrated offset.
                    step = Range.clip(step, min - Math.min(leftPos, rightPos),
                            max - Math.max(leftPos, rightPos));
                    leftPos += step;
                    rightPos += step;
                }
            }

            if (!live && gamepad1.yWasPressed()) {
                left.setPosition(leftPos);
                right.setPosition(rightPos);
                live = true;
            } else if (live && step != 0) {
                if (mode != Mode.RIGHT) left.setPosition(leftPos);
                if (mode != Mode.LEFT) right.setPosition(rightPos);
            }

            telemetry.addLine(live ? "LIVE - D-pad moves ramp" : "PREVIEW - Y applies both and goes live");
            telemetry.addData("Selected", mode);
            telemetry.addData("Left / Right targets", "%.3f / %.3f", leftPos, rightPos);
            telemetry.addData("Offset (right - left)", "%+.3f (limit +/-%.3f)", rightPos - leftPos, MAX_OFFSET);
            //telemetry.addData("Up / Down", "%.3f / %.3f", up, down);
            telemetry.addLine("X: left    B: right    A: both");
            telemetry.addLine("D-pad up/down: +/-0.001    right/left: +/-0.010");
            telemetry.update();
        }
    }
}
