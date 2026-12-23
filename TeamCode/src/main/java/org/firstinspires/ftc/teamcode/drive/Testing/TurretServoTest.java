package org.firstinspires.ftc.teamcode.drive.Testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.drive.Subsystems.Turret;

@Config
@TeleOp(name = "[TEST] Turret Servos", group = "Testing")
public class TurretServoTest extends LinearOpMode {
    public static double TARGET_DEGREES = 0;
    private static final double LEFT_MIN = 0.014, LEFT_ZERO = 0.686, LEFT_MAX = 0.966;
    private static final double RIGHT_MIN = 0.022, RIGHT_ZERO = 0.694, RIGHT_MAX = 0.974;
    private static final double HALF_OFFSET = (RIGHT_ZERO - LEFT_ZERO) / 2.0;
    // Full left is approximately -90 degrees. Assume linear travel to the right.
    private static final double POSITION_PER_DEGREE = (LEFT_MAX - LEFT_ZERO) / 90.0;

    /** Zero points backward. Positive degrees turn right, with forward at +180. */
    public static double leftPositionForDegrees(double degrees) {
        return Range.clip(LEFT_ZERO - degrees * POSITION_PER_DEGREE, LEFT_MIN, LEFT_MAX);
    }

    public static double rightPositionForDegrees(double degrees) {
        return Range.clip(RIGHT_ZERO - degrees * POSITION_PER_DEGREE, RIGHT_MIN, RIGHT_MAX);
    }

    private enum Mode { LEFT, RIGHT, BOTH }

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, "LeftServo");
        Servo right = hardwareMap.get(Servo.class, "RightServo");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);

        double min = 0;
        double max = 1;
        double leftMin = Math.max(min, LEFT_MIN), leftMax = Math.min(max, LEFT_MAX);
        double rightMin = Math.max(min, RIGHT_MIN), rightMax = Math.min(max, RIGHT_MAX);
        double leftPos = Range.clip(0.500 - HALF_OFFSET, leftMin, leftMax);
        double rightPos = Range.clip(0.500 + HALF_OFFSET, rightMin, rightMax);
        Mode mode = Mode.LEFT;

        telemetry.addData("START targets", "Left %.3f  Right %.3f", leftPos, rightPos);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        left.setPosition(leftPos);
        right.setPosition(rightPos);
        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) mode = Mode.LEFT;
            if (gamepad1.bWasPressed()) mode = Mode.RIGHT;
            if (gamepad1.aWasPressed()) mode = Mode.BOTH;
            double degrees = TARGET_DEGREES;
            if (gamepad1.yWasPressed() && Double.isFinite(degrees)) {
                mode = Mode.BOTH;
                leftPos = Range.clip(leftPositionForDegrees(degrees), leftMin, leftMax);
                rightPos = Range.clip(rightPositionForDegrees(degrees), rightMin, rightMax);
                left.setPosition(leftPos);
                right.setPosition(rightPos);
            }

            double step = 0;
            if (gamepad1.dpadUpWasPressed()) step += 0.001;
            if (gamepad1.dpadDownWasPressed()) step -= 0.001;
            if (gamepad1.dpadRightWasPressed()) step += 0.010;
            if (gamepad1.dpadLeftWasPressed()) step -= 0.010;

            // Limit the shared step before moving either servo to preserve the offset.
            if (mode != Mode.RIGHT) step = Range.clip(step, leftMin - leftPos, leftMax - leftPos);
            if (mode != Mode.LEFT) step = Range.clip(step, rightMin - rightPos, rightMax - rightPos);
            if (step != 0) {
                if (mode != Mode.RIGHT) {
                    leftPos += step;
                    left.setPosition(leftPos);
                }
                if (mode != Mode.LEFT) {
                    rightPos += step;
                    right.setPosition(rightPos);
                }
            }

            telemetry.addData("Selected", mode);
            telemetry.addData("Left target", "%.3f", leftPos);
            telemetry.addData("Right target", "%.3f", rightPos);
            telemetry.addData("Offset (right - left)", "%+.3f", rightPos - leftPos);
            telemetry.addLine("X: left    B: right    A: both");
            telemetry.addData("Y: apply Dashboard angle to both", "%.1f deg", degrees);
            telemetry.addLine("D-pad up/down: +/-0.001    right/left: +/-0.010");
            telemetry.update();
        }
    }
}
