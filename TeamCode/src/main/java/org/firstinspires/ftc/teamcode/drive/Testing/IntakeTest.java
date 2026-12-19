package org.firstinspires.ftc.teamcode.drive.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.Dom2XmlPullBuilder;

@Config
//@Disabled
@TeleOp (name = "[TEST] Shooter Motor", group = "Testing")
public class IntakeTest extends LinearOpMode {

    DcMotorEx ShooterMotor1;
    DcMotorEx ShooterMotor2;


    public static double power = 0;

    public static DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        ShooterMotor1 = hardwareMap.get(DcMotorEx.class, "ShooterMotor1");
        ShooterMotor2 = hardwareMap.get(DcMotorEx.class, "ShooterMotor2");
        ShooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        ShooterMotor1.setDirection(DcMotorSimple.Direction.FORWARD);
        ShooterMotor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ShooterMotor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        ShooterMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ShooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        ShooterMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ShooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        while (opModeInInit()){

        }
        waitForStart();

        while (opModeIsActive()){
            if(gamepad1.dpadRightWasPressed()){
                if(power + 0.1<1){
                    power+=0.1;
                }else {
                    power = 1;
                }
            }
            if(gamepad1.dpadLeftWasPressed()){
                if(power-0.1>0){
                    power-=0.1;
                }else {
                    power = 0;
                }
            }

            if(gamepad1.aWasPressed()){
                ShooterMotor1.setPower(power);
                ShooterMotor2.setPower(power);
            }
            if(gamepad1.bWasPressed()){
                ShooterMotor1.setPower(0);
                ShooterMotor2.setPower(0);
            }

            telemetry.addLine("Press A to set motors to the power");
            telemetry.addLine("Press B to stop motors");
            telemetry.addLine("Press Dpad left to decrease power");
            telemetry.addLine("Press Dpad right to increase power");

            telemetry.addData("Current requested Speed ",power);
            telemetry.addData("Current ShooterMotor1 Velocity", ShooterMotor1.getVelocity());
            telemetry.addData("Current ShooterMotor2 Velocity", ShooterMotor2.getVelocity());
            telemetry.update();
        }

    }
}
