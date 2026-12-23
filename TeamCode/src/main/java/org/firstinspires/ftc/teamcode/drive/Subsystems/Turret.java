package org.firstinspires.ftc.teamcode.drive.Subsystems;

import android.graphics.Point;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Turret {
    private final Servo right, left;
    private double lastCommandDegrees = 0;

    public static double RIGHT_TURRET_SERVO_INIT_POS = 0.694;
    public static double RIGHT_TURRET_SERVO_MAX_POS = 0.974;
    public static double RIGHT_TURRET_SERVO_MIN_POS = 0.022;
    public static double LEFT_TURRET_SERVO_INIT_POS = 0.686;
    public static double LEFT_TURRET_SERVO_MAX_POS = 0.966;
    public static double LEFT_TURRET_SERVO_MIN_POS = 0.014;

    public Turret(HardwareMap hwmap) {
        right = hwmap.get(Servo.class, "RightServo");
        left = hwmap.get(Servo.class, "LeftServo");
        right.setDirection(Servo.Direction.FORWARD);
        left.setDirection(Servo.Direction.FORWARD);
    }

    public void turretServoInit() {
        setTurretAngle(0);
    }

    private static double interpolate(double angle, double min, double middle, double max) {
        if (angle <= -180) return min;
        if (angle >= 90) return max;
        if (angle < 0) return middle + (angle / 180.0) * (middle - min);
        return middle + (angle / 90.0) * (max - middle);
    }

    public boolean setTurretAngle(double degrees) {
        if (!(degrees >= -180 && degrees <= 90)) return false;
        lastCommandDegrees = degrees;
        right.setPosition(interpolate(degrees, RIGHT_TURRET_SERVO_MIN_POS,
                RIGHT_TURRET_SERVO_INIT_POS, RIGHT_TURRET_SERVO_MAX_POS));
        left.setPosition(interpolate(degrees, LEFT_TURRET_SERVO_MIN_POS,
                LEFT_TURRET_SERVO_INIT_POS, LEFT_TURRET_SERVO_MAX_POS));
        return true;
    }
    public void setTurretPosition(double position) {
        if (!Double.isFinite(position)) return;
        double p = Math.max(RIGHT_TURRET_SERVO_MIN_POS,
                Math.min(position, RIGHT_TURRET_SERVO_MAX_POS));
        double delta = p - RIGHT_TURRET_SERVO_INIT_POS;
        double fraction = delta < 0
                ? delta / (RIGHT_TURRET_SERVO_INIT_POS - RIGHT_TURRET_SERVO_MIN_POS)
                : delta / (RIGHT_TURRET_SERVO_MAX_POS - RIGHT_TURRET_SERVO_INIT_POS);
        setTurretAngle(fraction * (delta < 0 ? 180.0 : 90.0));
    }

    public boolean aimAt(double x, double y, double headingDegrees, Point target) {
        if (target == null) return false;
        double dx = target.x - x;
        double dy = target.y - y;
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0 && dy == 0)) {
            return false;
        }
        double bearing = Math.toDegrees(Math.atan2(dy, dx));
        double angle = (bearing - headingDegrees - 180.0) % 360.0;
        if (angle < -180) angle += 360;
        if (angle >= 180) angle -= 360;
        // Allow for floating-point roundoff at the two mechanical limits.
        if (angle > 180 - 1e-9) angle = -180;
        if (angle > 90 && angle < 90 + 1e-9) angle = 90;
        // +180 and -180 point forward. The blind sector is (90, 180).
        if (angle > 90) {
            double limit;
            if (Math.abs(angle - 135) <= 1e-9) {
                // Tie: minimize travel from the last command, including manual moves.
                limit = lastCommandDegrees >= -45 ? 90 : -180;
            } else {
                limit = angle < 135 ? 90 : -180;
            }
            setTurretAngle(limit);
            return false;
        }
        return setTurretAngle(angle);
    }

    public boolean aimAtRadians(double x, double y, double headingRadians, Point target) {
        return aimAt(x, y, Math.toDegrees(headingRadians), target);
    }
}
