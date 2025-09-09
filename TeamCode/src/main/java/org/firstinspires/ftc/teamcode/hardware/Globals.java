package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Globals {

    public static Location ALLIANCE = Location.BLUE;

    public static Location SIDE = Location.HIGH;

    //TELEOP

    // SHOULDER
    public static double leftShoulderOffset = 0;
    public static double rightShoulderOffset = 0.04;
    public static double shoulder_init = 0.854;//0.86;  //5 stack
    public static double shoulder_pick2 = 0.854;
    public static double shoulder_safe = 0.81;
    public static double shoulder_pick3=0.835;
    public static double shoulder_pick5=0.815;

    public static double shoulder_pick6=0.792;
    public static double shoulder_drop = 0.383;
    public static double yawLeft=0.6;
    public static double yawMIDLeft=0.45;
    public static double yawMIDRight=0.35;
    public static double yawRight=0.127;

    public static double yawOffset=0.24;

    // ROTATE
    public static double rotateInit = 0.36;
    public static double rotatePick = 0.2839;//0.322
    public static double rotatePick5 = 0.24;
    public static double rotateDrop = 0.77;
    public static double rotateSafe = 0.46;
    // PLUNGER
    public static double gripSafe = 0.47; // 0.504
    public static double gripPull = 0.636;
    public static double gripMid = 0.57;//0.565;
    public static double gripPush = 0.425;
    public static double gripMax = 0.317;


    // LOCK
    public static  double lockOpen=0.55;   // STACK OF././.././././././l///////""""""""""""""""

    // 5 SAFE
    public static  double lockClose=0.18;  // STACK OF 3 SAFE
    public static  double lockMid=0.25;  // STACK OF 3 SAFE


    // CRANK
    public static  double crankOpen=0.15; // 0.277 for lifter low  // TODO Edit this
    public static  double crankMid=0.45; // TODO Edit this
    public static  double crankClose=0.99; // TODO Edit this

    public static  double bettercrankOpen=0.114; // 0.277 for lifter low
    public static  double bettercrankMid=0.45;

    public static double crankPush = 0.87;

    // LIFTER
    public static int lifterHigh=-1400;
    public static int lifterMid=-1000;
    public static int lifterMid_new=-850;//-820;best
    public static  int lifterLow=-800;//-760 best
    public static int lifterDown=0;
    public static int lifterUlta = -10;

    // Better LIFTER

    public static int BetterlifterSix =-2144;
    public static int BetterlifterFive=-1844;
    public static int BetterlifterFour=-1544;
    public static  int BetterlifterThree=-1244;
    public static  int BetterlifterTwo=-1082;
    public static  int BetterlifterLow=-880;//-
    public static int BetterlifterDown=0;

    public static double lifterPower = 1;

    // DRONE
    public static double droneClose = 0.371;
    public static double droneOpen = 0.72;

    // HANGER
    public static double hangerClose = 0.311;
    public static double hangerOpen = 0.67;

    public static int hangerMotorHome = 0;
    public static int hangMotorLift = -1500;

    public static boolean AUTO = false;
    public static boolean USING_IMU = true;
    public static boolean USE_WHEEL_FEEDFORWARD = false;
}
