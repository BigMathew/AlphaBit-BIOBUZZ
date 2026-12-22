package org.firstinspires.ftc.teamcode.drive.Subsystems.FlyWheelSetup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp
@Disabled
public class kVTuner extends OpMode {
    //sa fie pana cand ajunge la rpm dorit fara kP sa il mentina acolo
    Flywheel flywheel = new Flywheel();

    public static double kV = 0.00018; // schimba in 0.01 daca nu merge din prima
    public static double kS = 0.065; //aici pune kS de dincolo

    public static double goalRPM = 0;// aici sa pun cat vr la maxim testez singur si dupa verific daca si cum merge cat vr sa traga maxim pot pune 2 valori in dashboard sa vad daca da scale corect

    @Override
    public void init() {
       telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {

        double currentRPM = flywheel.getRpm();

        double rawPower = goalRPM <= 0
                ? 0
                : kV * goalRPM + kS;

        double power = Math.max(0, Math.min(1, rawPower));

        flywheel.setMotorPower(power);

        telemetry.addData("Target RPM", goalRPM);
        telemetry.addData("Actual RPM", currentRPM);
        telemetry.addData("Error", goalRPM - currentRPM);

        telemetry.addData("Raw Power", "%.6f", rawPower);
        telemetry.addData("Motor Power", "%.6f", power);

        telemetry.addData("kV", "%.8f", kV);
        telemetry.addData("kS", "%.6f", kS);
        telemetry.addData("TPS", flywheel.getTicksPerSec());
        telemetry.addData("CPR", Flywheel.encoderCPM);
    }
}
