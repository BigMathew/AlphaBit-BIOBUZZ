package org.firstinspires.ftc.teamcode.drive.Testing;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@TeleOp(name = "[TEST] SensorTest", group = "Testing")
public class SensorTest extends LinearOpMode {

    ColorSensor colorSensor;
    DistanceSensor distanceSensor;
    public static double RED_MIN_HUE = 0;
    public static double RED_MAX_HUE = 50;
    public static double BLUE_MIN_HUE = 185;
    public static double BLUE_MAX_HUE = 240;
    public static double YELLOW_HUE_MIN = 80;
    public static double YELLOW_HUE_MAX = 100;
    public static double MIN_SATURATION = 0.3;
    public static double MAX_DISTANCE = 100;

    public double distance;
    public int red;
    public int blue;
    public int green;
    //String hexColor;

    //NormalizedRGBA c;
    float[] hsvValues = new float[3];

    public enum BallColor {
        RED,
        BLUE,
        YELLOW,
        UNKNOWN,
        NONE
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        colorSensor = hardwareMap.get(ColorSensor.class,"color");
        distanceSensor = hardwareMap.get(DistanceSensor.class,"distance");

        while (opModeInInit()){

        }

        while (opModeIsActive()) {

            distance = distanceSensor.getDistance(DistanceUnit.MM);

            red = colorSensor.red();
            green = colorSensor.green();
            blue = colorSensor.blue();

            int max = Math.max(red, Math.max(green, blue));

            if (max > 0) {
                Color.RGBToHSV(
                        Math.round(255f * red / max),
                        Math.round(255f * green / max),
                        Math.round(255f * blue / max),
                        hsvValues
                );
            } else {
                hsvValues[0] = 0;
                hsvValues[1] = 0;
                hsvValues[2] = 0;
            }

            BallColor ballColor = getBallColor();

            telemetry.addData("Red", red);
            telemetry.addData("Green", green);
            telemetry.addData("Blue", blue);

            telemetry.addData("Hue", hsvValues[0]);
            telemetry.addData("Saturation", hsvValues[1]);
            telemetry.addData("Distance (mm)", distance);

            telemetry.addData("Detected Ball", ballColor);
            telemetry.addData("Ball Present", ballColor != BallColor.NONE);

            telemetry.addData("Sloth test", "Version 1");

            telemetry.update();
        }



    }

    public BallColor getBallColor() {

        if (Double.isNaN(distance) || distance > MAX_DISTANCE) {
            return BallColor.NONE;
        }

        if (hsvValues[1] < MIN_SATURATION) {
            return BallColor.UNKNOWN;
        }

        float hue = hsvValues[0];

        if (hue >= RED_MIN_HUE && hue <= RED_MAX_HUE) {
            return BallColor.RED;
        }

        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) {
            return BallColor.YELLOW;
        }

        if (hue >= BLUE_MIN_HUE && hue <= BLUE_MAX_HUE) {
            return BallColor.BLUE;
        }

        return BallColor.UNKNOWN;
    }

}
