package org.firstinspires.ftc.teamcode.drive.geometry;

public class MathUtils {
    public static double norm(double angle){
        return angle%(2*Math.PI);
    }

    /*     norm
    In simpler terms, this operation "wraps" the angle to ensure it stays within
    the bounds of one complete circle in radians, helping in cases where angles might
    exceed a full revolution or go into negative values
     */



    public static double normDelta(double angle){
        return (angle+Math.PI)%(2*Math.PI)-Math.PI;
    }
    public static double max(double... args){
        double max = args[0];
        for(double d : args){
            if(d > max) max = d;
        }
        return max;
    }
}
