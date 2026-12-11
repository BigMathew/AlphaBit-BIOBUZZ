package org.firstinspires.ftc.teamcode.drive.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@TeleOp(name = "[TEST] SensorTest", group = "Testing")
public class SensorTest extends LinearOpMode {

    ColorSensor colorSensor;
    DistanceSensor distanceSensor;
    public static double RED_ARGB = 0;
    public static double BLUE_ARGB = 0;
    public static double YELLOW_ARGB = 0;
    public static double MAX_DISTANCE;
    public static double SMALL_BALL_IN_INTAKE_DISTANCE = 0;
    public static double LARGE_BALL_IN_INTAKE_DISTANCE = 0;
    public double distance;
    public double red;
    public double blue;
    public double green;


    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        colorSensor = hardwareMap.get(ColorSensor.class,"color");
        distanceSensor = hardwareMap.get(DistanceSensor.class,"distance");

        while (opModeInInit()){

        }

        while (opModeIsActive()){
            distance = distanceSensor.getDistance(DistanceUnit.MM);
            red = colorSensor.red();
            blue = colorSensor.blue();
            green = colorSensor.green();
            if(gamepad1.aWasPressed()){
                colorSensor.enableLed(true);
            }
            if(gamepad1.bWasPressed()){
                colorSensor.enableLed(false);
            }

            telemetry.addLine("Press a to enable color sensor led ");

            telemetry.addLine("Press b to disable color sensor led ");
            telemetry.addLine();
            telemetry.addData("Color sensor red value",red);
            telemetry.addData("Color sensor blue value",blue);
            telemetry.addData("Color sensor green value",green);
            telemetry.addData("Distance sensor value",distance);
            telemetry.update();
        }



    }
}
