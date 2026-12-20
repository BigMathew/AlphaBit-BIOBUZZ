package org.firstinspires.ftc.teamcode.drive.Subsystems;

import static org.firstinspires.ftc.teamcode.drive.ConstantValues.INTAKE_DISTANCE_TRESHOLD;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RAMP_UP_POSITION;

import android.graphics.Color;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.drive.FieldTargets;
import org.firstinspires.ftc.teamcode.drive.Robot;

@Configurable

public class IntakeSystem {

    DcMotorEx Intake_LeftMotor;
    DcMotorEx Intake_RightMotor;
    DistanceSensor intakeDistanceSensor;
    ColorSensor colorSensor;

    Servo RampServoRight;
    Servo RampServoLeft;


    public static double INIT_RIGHT_RAMP_SERVO_POSITION = 0;
    public static double INIT_LEFT_RAMP_SERVO_POSITION = 0;//todo set init positions

    //region color
    public static double RED_MIN_HUE = 0;
    public static double RED_MAX_HUE = 50;
    public static double BLUE_MIN_HUE = 185;
    public static double BLUE_MAX_HUE = 240;
    public static double YELLOW_HUE_MIN = 80;
    public static double YELLOW_HUE_MAX = 100;
    public static double MIN_SATURATION = 0.3;
    public static double MAX_DISTANCE = 100;
    public int red;
    public int blue;
    public int green;
    float[] hsvValues = new float[3];
    //endregion

    public static double BALL_DISTANCE_MAX = 57;
    public static double BETWEEN_BALLS_MIN = 62;
    public static double BETWEEN_BALLS_MAX = 82;

    public static double EMPTY_DISTANCE = 100;
    private boolean betweenBalls = false;

    private FieldTargets.BallColor lastBallColor =
            FieldTargets.BallColor.UNKNOWN;


    public enum IntakeState{
        IDLE,
        INTAKING,
        OUTTAKING,
        FEEDING
    }
    private IntakeState state = IntakeState.IDLE;
    private IntakeState stateBeforeReject = IntakeState.IDLE;

    public IntakeSystem(HardwareMap hwmap){
        Intake_LeftMotor  = hwmap.get(DcMotorEx.class, "Intake_LeftMotor");
        Intake_RightMotor = hwmap.get(DcMotorEx.class,"Intake_RightMotor");
        RampServoLeft = hwmap.get(Servo.class,"RampServoLeft");
        RampServoLeft.setDirection(Servo.Direction.REVERSE);
        RampServoRight = hwmap.get(Servo.class, "RampServoRight");
        intakeDistanceSensor = hwmap.get(DistanceSensor.class, "IntakeDistanceSensor");
        colorSensor = hwmap.get(ColorSensor.class, "ColorSensor");

        Intake_RightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        Intake_LeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Intake_LeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Intake_RightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    }
    public double distanceIntakeSensor;
    boolean wasBallDetected;
    boolean RampUp;
    private boolean rejectingBall = false;
    boolean isPTOEngaged;
    private  FieldTargets.Alliance alliance;
    private boolean ballProcessed = false;

    private FieldTargets.BallColor detectedBall =   FieldTargets.BallColor.UNKNOWN;

    public void setAlliance(FieldTargets.Alliance alliance) {
        this.alliance = alliance;
    }

    public void update() {

        distanceIntakeSensor =
                intakeDistanceSensor.getDistance(DistanceUnit.CM);

        detectedBall = classifyBall();

        boolean validDistance =
                Double.isFinite(distanceIntakeSensor);

        boolean currentlyDetected =
                validDistance &&
                        distanceIntakeSensor < BALL_DISTANCE_MAX;

        boolean inBetweenBalls =
                validDistance &&
                        distanceIntakeSensor >= BETWEEN_BALLS_MIN &&
                        distanceIntakeSensor <= BETWEEN_BALLS_MAX;

        boolean farDistance =
                validDistance &&
                        distanceIntakeSensor > EMPTY_DISTANCE;

        //region Ball separation

        if (inBetweenBalls && ballProcessed) {

            betweenBalls = true;

        } else if (farDistance) {

            if (detectedBall == FieldTargets.BallColor.UNKNOWN) {

                // Ball has entered the robot
                ballProcessed = false;
                betweenBalls = false;
                lastBallColor = FieldTargets.BallColor.UNKNOWN;

            } else if (detectedBall == lastBallColor) {

                // Distance sensor is looking through a hole
                betweenBalls = false;

            } else if (ballProcessed) {

                // Possible next ball of a different color
                betweenBalls = true;
            }

        } else if (currentlyDetected && betweenBalls) {

            // A second ball has reached the sensor
            ballProcessed = false;
            betweenBalls = false;
        }

        //endregion

        //region Ball detection

        if (state == IntakeState.INTAKING ||
                state == IntakeState.FEEDING) {

            if (currentlyDetected && !ballProcessed) {

                if (detectedBall != FieldTargets.BallColor.UNKNOWN) {

                    handleNewBall(detectedBall);

                    lastBallColor = detectedBall;
                    ballProcessed = true;
                }
            }
        }

        //endregion

        if (state == IntakeState.INTAKING &&
                Robot.ballQueue.size() >= 4) {

            stopIntake();
        }

        wasBallDetected = currentlyDetected;
    }

    private void handleNewBall(FieldTargets.BallColor color){


        if(isOppositeAllianceColor(color)){
            rejectionRequested = true;
            return;
        }

        if(Robot.ballQueue.size()>=4){
            return;
        }

        if(color == FieldTargets.BallColor.YELLOW || isAllianceColor(color)){
            Robot.ballQueue.addLast(color);
        }
    }

    public FieldTargets.BallColor getDetectedBall() {
        return detectedBall;
    }

    private FieldTargets.BallColor classifyBall(){
        //region color
        red = colorSensor.red();
        green = colorSensor.green();
        blue = colorSensor.blue();

        int maxColor = Math.max(red, Math.max(green, blue));
        if (maxColor > 0) {
            Color.RGBToHSV(
                    Math.round(255f * red / maxColor),
                    Math.round(255f * green / maxColor),
                    Math.round(255f * blue / maxColor),
                    hsvValues
            );
        } else {
            hsvValues[0] = 0;
            hsvValues[1] = 0;
            hsvValues[2] = 0;
        }
        //endregion

        if (hsvValues[1] < MIN_SATURATION) {
            return FieldTargets.BallColor.UNKNOWN;
        }

        float hue = hsvValues[0];

        if (hue >= RED_MIN_HUE && hue <= RED_MAX_HUE) {
            return FieldTargets.BallColor.RED;
        }

        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) {
            return FieldTargets.BallColor.YELLOW;
        }

        if (hue >= BLUE_MIN_HUE && hue <= BLUE_MAX_HUE) {
            return FieldTargets.BallColor.BLUE;
        }

        return FieldTargets.BallColor.UNKNOWN;

    }

    private boolean isAllianceColor(FieldTargets.BallColor color) {
        return (alliance == FieldTargets.Alliance.RED && color == FieldTargets.BallColor.RED)
                || (alliance == FieldTargets.Alliance.BLUE && color == FieldTargets.BallColor.BLUE);
    }
    private boolean isOppositeAllianceColor(FieldTargets.BallColor color) {
        return (alliance == FieldTargets.Alliance.RED && color == FieldTargets.BallColor.BLUE)
                || (alliance == FieldTargets.Alliance.BLUE && color == FieldTargets.BallColor.RED);
    }

    private boolean rejectionRequested = false;

    public boolean isRejectionRequested(){
        return rejectionRequested;
    }

    public void clearRejectionRequested(){
        rejectionRequested = false;
    }

    public boolean hasValidBallAtIntake() {
        return Double.isFinite(distanceIntakeSensor)
                && distanceIntakeSensor < BALL_DISTANCE_MAX
                && (detectedBall == FieldTargets.BallColor.YELLOW
                || isAllianceColor(detectedBall));
    }

    public boolean isIntakeClear() {
        return Double.isFinite(distanceIntakeSensor)
                && distanceIntakeSensor > EMPTY_DISTANCE
                && detectedBall == FieldTargets.BallColor.UNKNOWN;
    }


    public void initIntakeServos(){
        RampServoLeft.setPosition(INIT_LEFT_RAMP_SERVO_POSITION);
        RampServoRight.setPosition(INIT_RIGHT_RAMP_SERVO_POSITION);

    }

    public void Intake(){
        state = IntakeState.INTAKING;
        Intake_LeftMotor.setPower(1);
        Intake_RightMotor.setPower(1);

    }
    public void Outtake(){
        state = IntakeState.OUTTAKING;
        Intake_LeftMotor.setPower(-1);
        Intake_RightMotor.setPower(-1);
    }

    public void stopIntake(){
        state = IntakeState.IDLE;
        Intake_LeftMotor.setPower(0);
        Intake_RightMotor.setPower(0);
    }

    public void Feed(){
        state = IntakeState.FEEDING;

        Intake_LeftMotor.setPower(1);
        Intake_RightMotor.setPower(1);
    }
    public void stopFeeding(){
        stopIntake();
    }

    public void rampUp(){
        RampUp = true;
        RampServoRight.setPosition(RAMP_UP_POSITION);
        RampServoLeft.setPosition(RAMP_UP_POSITION);
    }

    public void rampDown(){
        RampUp = false;
        RampServoRight.setPosition(RAMP_DOWN_POSITION);
        RampServoLeft.setPosition(RAMP_DOWN_POSITION);
    }

    public void toggleRamp(){
        if(RampUp){
            rampDown();
        }else{
            rampUp();
        }
    }

}
