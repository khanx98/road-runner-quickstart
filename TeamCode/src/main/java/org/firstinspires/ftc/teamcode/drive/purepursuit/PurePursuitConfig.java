package org.firstinspires.ftc.teamcode.drive.purepursuit;

import com.acmerobotics.dashboard.config.Config;

@Config
public class PurePursuitConfig {

    public static double xP = 0.095;
    public static double xD = 0.011;

    public static double yP = 0.09;
    public static double yD = 0.011;


    public static double hP = 1.6;
    public static double hD = 0.045;

//    public static double xP = 0.03;
//    public static double xD = 0.015;
//
//    public static double yP = 0.03;
//    public static double yD = 0.015;
//
//    public static double hP = 0.0;
//    public static double hD = 0.0;

    public static double xI = 0;

    public static double yI = 0.0;//0.011;
    public static double hI = 0;//0.0025;

    public static double MAX_TRANSLATIONAL_SPEED = 1;//0.5;    //Max Velocity
    public static double MAX_ROTATIONAL_SPEED = 0.8;              //Max Angular Velocity
    public static double X_GAIN = 2.00;                           //May be Lateral Multiplier

    public static double ALLOWED_TRANSLATIONAL_ERROR = 1;//1;//suggested 0.5
    public static double ALLOWED_HEADING_ERROR = 0.02;

    public static double distance_x = 0;
    public static double distance_y = 60;
    public static double heading_angle = 0;
    public static double look_ahed = 12;
}
