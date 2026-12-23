package org.firstinspires.ftc.teamcode.drive.Subsystems;

import android.graphics.Point;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Turret {

    private final Servo right, left;

    private double lastCommandDegrees = 180;

    // Right servo
    public static double RIGHT_TURRET_SERVO_MIN_POS = 0.022;
    public static double RIGHT_TURRET_SERVO_FORWARD_POS = 0.154;
    public static double RIGHT_TURRET_SERVO_INIT_POS = 0.694;
    public static double RIGHT_TURRET_SERVO_MAX_POS = 0.974;

    // Left servo
    public static double LEFT_TURRET_SERVO_MIN_POS = 0.014;
    public static double LEFT_TURRET_SERVO_FORWARD_POS = 0.146;
    public static double LEFT_TURRET_SERVO_INIT_POS = 0.686;
    public static double LEFT_TURRET_SERVO_MAX_POS = 0.966;

    // Mechanical limits
    public static double MIN_ANGLE = -44;
    public static double MAX_ANGLE = 270;

    public Turret(HardwareMap hwmap) {

        right = hwmap.get(Servo.class, "RightServo");
        left = hwmap.get(Servo.class, "LeftServo");

        right.setDirection(Servo.Direction.FORWARD);
        left.setDirection(Servo.Direction.FORWARD);
    }

    public void turretServoInit() {
        setTurretAngle(180);
    }

    private static double map(
            double value,
            double inputMin,
            double inputMax,
            double outputMin,
            double outputMax) {

        return outputMin
                + (value - inputMin)
                / (inputMax - inputMin)
                * (outputMax - outputMin);
    }

    private static double interpolate(
            double angle,
            double min,
            double forward,
            double back,
            double max) {

        if (angle <= 0) {
            return map(angle, MIN_ANGLE, 0,
                    min, forward);
        }

        if (angle <= 180) {
            return map(angle, 0, 180,
                    forward, back);
        }

        return map(angle, 180, MAX_ANGLE,
                back, max);
    }

    public boolean setTurretAngle(double degrees) {

        if (!Double.isFinite(degrees)
                || degrees < MIN_ANGLE
                || degrees > MAX_ANGLE) {
            return false;
        }

        lastCommandDegrees = degrees;

        right.setPosition(interpolate(
                degrees,
                RIGHT_TURRET_SERVO_MIN_POS,
                RIGHT_TURRET_SERVO_FORWARD_POS,
                RIGHT_TURRET_SERVO_INIT_POS,
                RIGHT_TURRET_SERVO_MAX_POS
        ));

        left.setPosition(interpolate(
                degrees,
                LEFT_TURRET_SERVO_MIN_POS,
                LEFT_TURRET_SERVO_FORWARD_POS,
                LEFT_TURRET_SERVO_INIT_POS,
                LEFT_TURRET_SERVO_MAX_POS
        ));

        return true;
    }

    public void setTurretPosition(double position) {

        if (!Double.isFinite(position)) return;

        double p = Math.max(
                RIGHT_TURRET_SERVO_MIN_POS,
                Math.min(position, RIGHT_TURRET_SERVO_MAX_POS)
        );

        double angle;

        if (p <= RIGHT_TURRET_SERVO_FORWARD_POS) {

            angle = map(p,
                    RIGHT_TURRET_SERVO_MIN_POS,
                    RIGHT_TURRET_SERVO_FORWARD_POS,
                    MIN_ANGLE, 0);

        } else if (p <= RIGHT_TURRET_SERVO_INIT_POS) {

            angle = map(p,
                    RIGHT_TURRET_SERVO_FORWARD_POS,
                    RIGHT_TURRET_SERVO_INIT_POS,
                    0, 180);

        } else {

            angle = map(p,
                    RIGHT_TURRET_SERVO_INIT_POS,
                    RIGHT_TURRET_SERVO_MAX_POS,
                    180, MAX_ANGLE);
        }

        setTurretAngle(Math.max(MIN_ANGLE,
                Math.min(angle, MAX_ANGLE)));
    }

    public boolean aimAt(
            double x,
            double y,
            double headingDegrees,
            Point target) {

        if (target == null) return false;

        double dx = target.x - x;
        double dy = target.y - y;

        if (!Double.isFinite(dx)
                || !Double.isFinite(dy)
                || !Double.isFinite(headingDegrees)
                || (dx == 0 && dy == 0)) {
            return false;
        }

        double bearing = Math.toDegrees(
                Math.atan2(dy, dx)
        );

        double angle = bearing - headingDegrees;

        // Normalize to [0, 360)
        angle = ((angle % 360) + 360) % 360;

        // Convert reachable negative angles
        if (angle >= 360 + MIN_ANGLE) {
            angle -= 360;
        }

        // Target inside the deadzone
        if (angle > MAX_ANGLE) {

            double distanceToMax = angle - MAX_ANGLE;
            double distanceToMin = 360 + MIN_ANGLE - angle;

            if (Math.abs(distanceToMax - distanceToMin) < 1e-9) {

                double middle = (MIN_ANGLE + MAX_ANGLE) / 2;

                setTurretAngle(
                        lastCommandDegrees >= middle
                                ? MAX_ANGLE
                                : MIN_ANGLE
                );

            } else {

                setTurretAngle(
                        distanceToMax < distanceToMin
                                ? MAX_ANGLE
                                : MIN_ANGLE
                );
            }

            return false;
        }

        return setTurretAngle(angle);
    }

    public boolean aimAtRadians(
            double x,
            double y,
            double headingRadians,
            Point target) {

        return aimAt(x, y,
                Math.toDegrees(headingRadians), target);
    }

    public double getLastCommandDegrees() {
        return lastCommandDegrees;
    }
}