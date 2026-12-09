package org.firstinspires.ftc.teamcode.drive;

import android.graphics.Point;

public class FieldTragets {

    public static final Point RED_BASKET_TOP = new Point(57,87);
    public static final Point RED_BASKET_BOTTOM = new Point(57,54);
    public static final Point BLUE_BASKET_TOP = new Point(84,87);
    public static final Point BLUE_BASKET_BOTTOM = new Point(84,54);

    public enum Alliance {
        RED,
        BLUE
    }

    public enum Basket{
        TOP,
        BOTTOM
    }
    public enum BallColor{
        RED,
        BLUE,
        YELLOW,
        UNKNOWN
    }

    public static Point getBasket(Alliance alliance, Basket basket){
        if(alliance == Alliance.RED){
            return basket == Basket.TOP ? RED_BASKET_TOP : RED_BASKET_BOTTOM;
        }else {
            return  basket == Basket.TOP ? BLUE_BASKET_TOP : BLUE_BASKET_BOTTOM;
        }
    }

}
