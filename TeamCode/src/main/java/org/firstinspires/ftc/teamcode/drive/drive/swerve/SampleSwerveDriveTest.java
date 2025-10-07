//package org.firstinspires.ftc.teamcode.drive.drive.swerve;
//
//import static org.firstinspires.ftc.teamcode.hardware.Globals.USE_WHEEL_FEEDFORWARD;
//import static java.lang.Math.atan2;
//import static java.lang.Math.hypot;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.roadrunner.Pose2d;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.teamcode.Localizer;
//import org.firstinspires.ftc.teamcode.drive.drive.Drivetrain;
//import org.firstinspires.ftc.teamcode.drive.geometry.MathUtils;
//import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
//import org.firstinspires.ftc.teamcode.drive.localizer.SwervePinpoinLocalizer;
//import org.firstinspires.ftc.teamcode.hardware.AbsoluteAnalogEncoder;
//import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
//
//@Config
//public class SampleSwerveDriveTest implements Drivetrain {
//    public SwerveModule frontLeftModule, backLeftModule, backRightModule, frontRightModule;
//    public SwerveModule[] modules;
//
//    //TODO LOCALIZER CONSTANT
//    public final Localizer localizer;
//    public static double inchPerTick=0.001963;
//
//
//
//
//
//    public static double TRACK_WIDTH = 10.157, WHEEL_BASE = 10.157;
//    private final double R;
//    public static double frontLeftOffset = 0.07, frontRightOffset = 0.07, backLeftOffset = -0.07, backRightOffset = 0.07;
//
//    public static boolean maintainHeading = false;
//
//    double[] ws = new double[4];   //wheel speed
//    double[] wa = new double[4];   //wheel angle
//    double max = 0.0;
//
//    public final double minPow = 0.1;
//    public static double imuOffset = 0.0;
//
//    private boolean locked = false;
//
//    public SampleSwerveDriveTest(RobotHardware robot, HardwareMap map, Pose2d initialPose) {
//        frontLeftModule = new SwerveModule(robot.frontLeftMotor, robot.frontLeftServo, new AbsoluteAnalogEncoder(robot.frontLeftEncoder, 3.3).zero(frontLeftOffset).setInverted(true));
//        backLeftModule = new SwerveModule(robot.backLeftMotor, robot.backLeftServo, new AbsoluteAnalogEncoder(robot.backLeftEncoder, 3.3).zero(backLeftOffset).setInverted(true));
//        backRightModule = new SwerveModule(robot.backRightMotor, robot.backRightServo, new AbsoluteAnalogEncoder(robot.backRightEncoder, 3.3).zero(backRightOffset).setInverted(true));
//        frontRightModule = new SwerveModule(robot.frontRightMotor, robot.frontRightServo, new AbsoluteAnalogEncoder(robot.frontRightEncoder, 3.3).zero(frontRightOffset).setInverted(true));
//
//        modules = new SwerveModule[]{frontLeftModule, frontRightModule, backRightModule, backLeftModule};
//        for (SwerveModule m : modules) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        R = hypot(TRACK_WIDTH, WHEEL_BASE);
//
//        //TODO SETUP LOCALIZER HERE
//        localizer=new SwervePinpoinLocalizer(map,inchPerTick,initialPose);
//
//    }
//
//
//    public void read() {
//        for (SwerveModule module : modules) module.read();
//
//    }
//    public double print() {
//        double pos=modules[0].read();
//        return pos;
//    }
//
//
//
//    @Override
//    public void set(Pose pose) {
//        double x = pose.x, y = pose.y, head = pose.heading;
//
//        //x=Forward(FWD),y=Strafe(STR),heading-RCW
//        // R = hypot(TRACK_WIDTH, WHEEL_BASE);
//
//        double a = x - head * (WHEEL_BASE / R),
//                b = x + head * (WHEEL_BASE / R),
//                c = y - head * (TRACK_WIDTH / R),
//                d = y + head * (TRACK_WIDTH / R);
//
////        if (locked) {
////            ws = new double[]{0, 0, 0, 0};
////            wa = new double[]{Math.PI / 4, -Math.PI / 4, Math.PI / 4, -Math.PI / 4};
////        } else {
//        ws = new double[]{hypot(b, c), hypot(b, d), hypot(a, d), hypot(a, c)};
//        if (!maintainHeading){
//            wa = new double[]{atan2(b, c), atan2(b, d), atan2(a, d), atan2(a, c)};
//        }
////            else {
////                wa = new double[]{0,0,0,0};
////            }
//
////        }
//
//        max = MathUtils.max(ws);    //max() take double array as input
//    }
//
//    public void write() {
//        for (int i = 0; i < 4; i++) {
//            SwerveModule m = modules[i];
//            if (Math.abs(max) > 1) ws[i] /= max;//just to set up  the 4 wheel speeds are now in the range 0 to +1
//            m.setMotorPower(Math.abs(ws[i]) + ((USE_WHEEL_FEEDFORWARD) ? minPow * Math.signum(ws[i]) : 0));
//            //m.setMotorPower(Math.abs(ws[i])); //try this
//            m.setTargetRotation(MathUtils.norm(wa[i]));//angle set
//        }
//    }
//
//    public void updateModules() {
//        for (SwerveModule m : modules) m.update();
//    }
//
////    public void setLocked(boolean locked){
////        this.locked = locked;
////    }
//
////    public boolean isLocked(){
////        return locked;
////    }
//
//    public String getTelemetry() {
//        return frontLeftModule.getTelemetry("leftFrontModule") + "\n" +
//                backLeftModule.getTelemetry("leftRearModule") + "\n" +
//                frontRightModule.getTelemetry("rightFrontModule") + "\n" +
//                backRightModule.getTelemetry("rightRearModule") + "\n";
//    }
//
//
//}