package org.firstinspires.ftc.teamcode.drive.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class IntakeSystem {

    DcMotorEx Intake_LeftMotor;
    DcMotorEx Intake_RightMotor;
    DistanceSensor intakeDistanceSensor;

    public IntakeSystem(HardwareMap hwmap){
        Intake_LeftMotor  = hwmap.get(DcMotorEx.class, "Intake_LeftMotor");
        Intake_RightMotor = hwmap.get(DcMotorEx.class,"Intake_RightMotor");
        intakeDistanceSensor = hwmap.get(DistanceSensor.class, "IntakeDistanceSensor");

        Intake_RightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        Intake_LeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Intake_LeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Intake_RightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void Intake(){
        Intake_LeftMotor.setPower(1);
        Intake_RightMotor.setPower(1);
    }

    public void stopIntake(){
        Intake_LeftMotor.setPower(0);
        Intake_RightMotor.setPower(0);
    }

    public double getDistance(DistanceUnit unit){
        if (intakeDistanceSensor != null) {
            return intakeDistanceSensor.getDistance(unit);
        }
        return 0.0;
    }

    public double getDistance(){
        return getDistance(DistanceUnit.CM);
    }
}
