package org.firstinspires.ftc.teamcode.drive.Subsystems;

import static org.firstinspires.ftc.teamcode.drive.ConstantValues.INTAKE_DISTANCE_TRESHOLD;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.LEFT_RAMP_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.LEFT_SERVO_RAMP_UP_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RIGHT_RAMP_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.drive.ConstantValues.RIGHT_SERVO_RAMP_UP_POSITION;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
import org.firstinspires.ftc.teamcode.drive.ConstantValues;
import org.firstinspires.ftc.teamcode.drive.FieldTargets;
import org.firstinspires.ftc.teamcode.drive.Robot;

@Configurable

public class IntakeSystem {

    DcMotorEx Intake_LeftMotor;//lower intake
    DcMotorEx Intake_RightMotor; //upper rung
    DistanceSensor intakeDistanceSensor;
    DistanceSensor colorDistanceSensor;
    ColorSensor colorSensor;

    Servo RampServoRight;
    Servo RampServoLeft;


    public static double INIT_RIGHT_RAMP_SERVO_POSITION = RIGHT_SERVO_RAMP_UP_POSITION;
    public static double INIT_LEFT_RAMP_SERVO_POSITION = LEFT_SERVO_RAMP_UP_POSITION;

    //region color
    public static double RED_MIN_HUE = 0;
    public static double RED_MAX_HUE = 50;
    public static double BLUE_MIN_HUE = 185;
    public static double BLUE_MAX_HUE = 240;
    public static double YELLOW_HUE_MIN = 75;
    public static double YELLOW_HUE_MAX = 110;
    public static double MIN_SATURATION = 0.3;
    public static int ALPHA_BALL_MIN = 150;
    public static int ALPHA_EMPTY_MAX = 90;

    public int alpha;
    public static double MAX_DISTANCE = 100;
    public int red;
    public int blue;
    public int green;
    float[] hsvValues = new float[3];
    //endregion

    public double colorDistance;

    public static double BALL_DISTANCE_MAX = 70; //todo idk frate sa imi bag cv in el mai am de testat sa ma fut in el intake
    public static double BETWEEN_BALLS_MIN = 56;
    public static double BETWEEN_BALLS_MAX = 72;
    public static double EMPTY_DISTANCE = 105;
    private boolean pendingBall = false;
    private final ElapsedTime pendingTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopTime;
    private double lastPeakDistance = 0;
    private int resetReason = 0;
    private double lastDetectionInterval = 0;
    private boolean hasPreviousDetection = false;
    public static double BIG_BALL_PROTECTION_MS = 170;

    private final ElapsedTime bigBallTimer = new ElapsedTime();

    private FieldTargets.BallColor previousDetection =
            FieldTargets.BallColor.UNKNOWN;

    private double bigBallInterval = 0;
    private int ignoredDuplicates = 0;


    private boolean previousDetectionBlue = false;

    private double blueInterval = 0;

    private final ElapsedTime lastBallTimer = new ElapsedTime();

    public static double COLOR_WINDOW_MS = 130;

    // Per intake instance. Keep the last failure visible across later successes.
    private int pendingTimeoutCount;
    private double lastTimeoutAgeMs;
    private String lastRejectionReason = "NONE";
    private int queuedCount;
    private FieldTargets.BallColor lastQueuedColor = FieldTargets.BallColor.UNKNOWN;

    private double peakDistance = 0;
    private boolean betweenBalls = false;

    public static double FEED_REVERSE_POWER = 0.5;
    public static double FEED_REVERSE_TIME = 120; // ms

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
        RampServoRight = hwmap.get(Servo.class, "RampServoRight");
        RampServoRight.setDirection(Servo.Direction.REVERSE);

        intakeDistanceSensor = hwmap.get(DistanceSensor.class, "IntakeDistanceSensor");
        colorSensor = hwmap.get(ColorSensor.class, "ColorSensor");
        colorDistanceSensor = hwmap.get(DistanceSensor.class,"ColorSensor");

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
        loopTime = loopTimer.milliseconds();
        loopTimer.reset();

        boolean colorSensorOccupied = alpha >= ALPHA_BALL_MIN;

        boolean colorSensorClear = alpha <= ALPHA_EMPTY_MAX;

        distanceIntakeSensor =
                intakeDistanceSensor.getDistance(DistanceUnit.MM);

        detectedBall = classifyBall();

        boolean validDistance =
                Double.isFinite(distanceIntakeSensor)
                        && distanceIntakeSensor > 0
                        && distanceIntakeSensor <= 2000;

        boolean currentlyDetected =
                validDistance &&
                        distanceIntakeSensor <= BALL_DISTANCE_MAX;

        boolean processingEnabled =
                state == IntakeState.INTAKING ||
                        state == IntakeState.FEEDING;

        //region Ball separation

        if (validDistance && ballProcessed) {

            if (!currentlyDetected) {

                peakDistance = Math.max(
                        peakDistance,
                        distanceIntakeSensor
                );

                betweenBalls =
                        peakDistance >= BETWEEN_BALLS_MIN &&
                                peakDistance <= BETWEEN_BALLS_MAX;

                if (peakDistance >= EMPTY_DISTANCE) {

                    lastPeakDistance = peakDistance;
                    resetReason = 1;

                    ballProcessed = false;
                    betweenBalls = false;
                    peakDistance = 0;
                }

            } else {

                if (betweenBalls) {

                    lastPeakDistance = peakDistance;
                    resetReason = 2;

                    ballProcessed = false;
                }

                peakDistance = 0;
                betweenBalls = false;
            }
        }

        //endregion

        //region Pending ball detection

        if (!processingEnabled && pendingBall) {
            lastRejectionReason = "PROCESSING_DISABLED";
            pendingBall = false;
        }

        if (pendingBall) {
            double ageMs = pendingTimer.milliseconds();
            if (ageMs > COLOR_WINDOW_MS) {
                // A new window can still open below on this same update.
                pendingTimeoutCount++;
                lastTimeoutAgeMs = ageMs;
                lastRejectionReason = "WINDOW_EXPIRED";
                pendingBall = false;
            }
        }

        if (processingEnabled &&
                currentlyDetected &&
                !ballProcessed &&
                !pendingBall) {

            pendingBall = true;
            pendingTimer.reset();
        }

        //endregion

        //region Color confirmation

        if (processingEnabled &&
                pendingBall &&
                detectedBall != FieldTargets.BallColor.UNKNOWN) {

            boolean duplicate = false;

            boolean bigBall =
                    detectedBall == FieldTargets.BallColor.BLUE ||
                            detectedBall == FieldTargets.BallColor.RED;

            if (bigBall) {

                bigBallInterval = bigBallTimer.milliseconds();

                if (previousDetection == detectedBall &&
                        bigBallInterval < BIG_BALL_PROTECTION_MS) {

                    duplicate = true;
                    ignoredDuplicates++;
                    lastRejectionReason = "DUPLICATE_" + detectedBall;
                }

                bigBallTimer.reset();
            }

            previousDetection = detectedBall;

            if (!duplicate) {

                handleNewBall(detectedBall);

                lastBallColor = detectedBall;
            }

            ballProcessed = !(validDistance &&
                    distanceIntakeSensor >= EMPTY_DISTANCE);

            pendingBall = false;
            betweenBalls = false;
            peakDistance = 0;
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
            lastRejectionReason = "OPPONENT_" + color;
            rejectionRequested = true;
            return;
        }

        if(Robot.ballQueue.size()>=4){
            lastRejectionReason = "QUEUE_FULL";
            return;
        }

        if(color == FieldTargets.BallColor.YELLOW || isAllianceColor(color)){
            Robot.ballQueue.addLast(color);
            queuedCount++;
            lastQueuedColor = color;
        } else {
            lastRejectionReason = "NO_ALLIANCE_MATCH";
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
        alpha = colorSensor.alpha();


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
        Intake_LeftMotor.setPower(0.65);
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

    public void reverseBeforeFeed(){
        state = IntakeState.FEEDING;

        Intake_LeftMotor.setPower(-FEED_REVERSE_POWER);
        Intake_RightMotor.setPower(-FEED_REVERSE_POWER);
    }

    public void rampUp(){
        RampUp = true;
        RampServoRight.setPosition(RIGHT_SERVO_RAMP_UP_POSITION);
        RampServoLeft.setPosition(LEFT_SERVO_RAMP_UP_POSITION);
    }

    public void rampDown(){
        RampUp = false;
        RampServoRight.setPosition(RIGHT_RAMP_DOWN_POSITION);
        RampServoLeft.setPosition(LEFT_RAMP_DOWN_POSITION);
    }

    public void toggleRamp(){
        if(RampUp){
            rampDown();
        }else{
            rampUp();
        }
    }

    public void graphSensors() {

        TelemetryPacket packet = new TelemetryPacket();

        // Distance sensor
        if (Double.isFinite(distanceIntakeSensor)) {
            packet.put("Distance MM", distanceIntakeSensor);
        }

        // RGB
        packet.put("Red", red);
        packet.put("Green", green);
        packet.put("Blue", blue);

        // HSV
        packet.put("Hue", hsvValues[0]);
        packet.put("Saturation", hsvValues[1] * 100);

        // Raw color intensity
        packet.put("Intensity", Math.max(red, Math.max(green, blue)));

        // Detection logic
        packet.put("Ball Processed", ballProcessed ? 1 : 0);
        packet.put("Between Balls", betweenBalls ? 1 : 0);
        packet.put("Intake Clear", isIntakeClear() ? 1 : 0);
        packet.put("Ball Count", Robot.ballQueue.size());

        // Distance thresholds
        packet.put("Ball Threshold", BALL_DISTANCE_MAX);
        packet.put("Gap Min", BETWEEN_BALLS_MIN);
        packet.put("Gap Max", BETWEEN_BALLS_MAX);
        packet.put("Empty Threshold", EMPTY_DISTANCE);

        // Text telemetry
        packet.put("Detected Color", detectedBall.toString());
        packet.put("Last Color", lastBallColor.toString());

        packet.put("Between Balls", betweenBalls ? 80 : 0);

        packet.put("Ball Processed", ballProcessed ? 60 : 0);

        packet.put("Ball Count", Robot.ballQueue.size() * 20);

        packet.put("Color Detected",
                detectedBall != FieldTargets.BallColor.UNKNOWN ? 100 : 0);

        packet.put("Peak Distance", peakDistance);


        packet.put("Hue", hsvValues[0]);
        packet.put("Saturation", hsvValues[1] * 100);

        packet.put("Red", red);
        packet.put("Green", green);
        packet.put("Blue", blue);

        packet.put("Yellow Detected",
                detectedBall == FieldTargets.BallColor.YELLOW ? 90 : 0);

        packet.put("Blue Detected",
                detectedBall == FieldTargets.BallColor.BLUE ? 80 : 0);

        packet.put("Distance Detected",
                distanceIntakeSensor <= BALL_DISTANCE_MAX ? 70 : 0);

        packet.put("Processing Enabled",
                state == IntakeState.INTAKING ||
                        state == IntakeState.FEEDING ? 60 : 0);
        packet.put("Pending Ball", pendingBall ? 80 : 0);

        double pendingAgeMs = pendingBall ? pendingTimer.milliseconds() : 0;
        packet.put("Pending Time", pendingAgeMs);
        packet.put("Pending Age MS", pendingAgeMs);
        packet.put("Color Window MS", COLOR_WINDOW_MS);
        packet.put("Pending Timeout Count", pendingTimeoutCount);
        packet.put("Last Timeout Age MS", lastTimeoutAgeMs);
        packet.put("Last Rejection Reason", lastRejectionReason);
        packet.put("Queued Total", queuedCount);
        packet.put("Last Queued Color", lastQueuedColor.toString());

        packet.put("Ball Processed", ballProcessed ? 60 : 0);
        packet.put("Loop Time MS", loopTime);
        packet.put("Last Peak", lastPeakDistance);
        packet.put("Reset Reason", resetReason * 20);

        packet.put("Blue Detected",
                detectedBall == FieldTargets.BallColor.BLUE ? 85 : 0);

        packet.put("Yellow Detected",
                detectedBall == FieldTargets.BallColor.YELLOW ? 95 : 0);

        if (Double.isFinite(colorDistance)) {
            packet.put("Color Distance MM", colorDistance);
        }

        packet.put("Color Alpha", colorSensor.alpha());
        packet.put("Detection Interval MS", lastDetectionInterval);

        packet.put("Blue Interval MS",
                Math.min(blueInterval, 350));

        packet.put("Protection Threshold",
                BIG_BALL_PROTECTION_MS);

        packet.put("Ignored Duplicates",
                ignoredDuplicates);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

}
