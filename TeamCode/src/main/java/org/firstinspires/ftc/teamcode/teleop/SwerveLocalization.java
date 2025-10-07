package org.firstinspires.ftc.teamcode.teleop;


import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeRadians;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands.PositionCommand;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SampleSwerveDrive;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.drive.geometry.Point;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.hardware.Globals;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.List;

@Config
@TeleOp
public class SwerveLocalization extends CommandOpMode {
    private ElapsedTime timer;
    private double loopTime = 0;

    public static double position;

    private boolean pHeadingLock = true;
    private double targetHeading;

//    SwervePinpoinLocalizer localizer;

    private final RobotHardware robot = RobotHardware.getInstance();

    private final RobotHardware rob=null;
    private SampleSwerveDrive drivetrain;


    private SlewRateLimiter fw;
    private SlewRateLimiter str;

    //heading pid
    public static double kp=1.3;//1.1; //1.3b
    public static double ki=0.04;
    public static double kd=0.64;
    public static double kf=0;

    private final PIDFController hController = new PIDFController(kp, ki, kd, kf);


    private boolean lock_robot_heading = false;

    //BULK READ
    List<LynxModule> allHubs = null;

    //TODO DRIVE
    public static double fw_r = 20;
    public static double str_r = 20;
    public static double headingAmount=0.6;
    public static double scalingFactor=1.2;

    public Pose2d startPose=new Pose2d(0,0,0);

    @Override
    public void initialize() {

        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Globals.AUTO = true;
        Globals.USING_IMU = true;
        Globals.USE_WHEEL_FEEDFORWARD = false;

        robot.init(hardwareMap,startPose);
        drivetrain = new SampleSwerveDrive(robot,hardwareMap,startPose);
        robot.enabled = true;
        allHubs = hardwareMap.getAll(LynxModule.class);


        for(LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.addData("orientation",drivetrain.getTelemetry());

        drivetrain.frontLeftModule.setTargetRotation(0);
        drivetrain.frontRightModule.setTargetRotation(0);
        drivetrain.backRightModule.setTargetRotation(0);
        drivetrain.backLeftModule.setTargetRotation(0);
    }

    @Override
    public void run() {
        double loop = System.nanoTime();
        super.run();
        if (timer == null) {
            timer = new ElapsedTime();
            robot.startIMUThread(this);
            fw = new SlewRateLimiter(fw_r);
            str = new SlewRateLimiter(str_r);
        }

        robot.read(drivetrain);


        if (gamepad1.right_stick_button && Globals.USING_IMU) {
            SwerveDrivetrain.imuOffset = robot.getAngle() + Math.PI;
        }


        double turn = gamepad1.right_stick_x;
        if (Math.abs(turn) > 0.01) {
            lock_robot_heading = false;
        }

        double headingCorrection;
        double error = normalizeRadians(normalizeRadians(targetHeading) - normalizeRadians(robot.getAngle()));

        headingCorrection = hController.calculate(0, error) * 12.4 / robot.getVoltage();

        if (Math.abs(headingCorrection) < 0.01) {
            headingCorrection = 0;
        }

        SwerveDrivetrain.maintainHeading =
                (Math.abs(gamepad1.left_stick_x) < 0.002 &&
                        Math.abs(gamepad1.left_stick_y) < 0.002 &&
                        Math.abs(turn) < 0.002) &&
                        Math.abs(headingCorrection) < 0.02;


        double rotationAmount = (Globals.USING_IMU) ? robot.getAngle() - SwerveDrivetrain.imuOffset : 0;
        Pose drive = new Pose(
                new Point(-joystickScalar(gamepad1.left_stick_y, 0.001),

                        -joystickScalar(gamepad1.left_stick_x, 0.001)).rotate(rotationAmount),
                lock_robot_heading ? headingCorrection :
                        joystickScalar(-turn, 0.01)
        );

        if(gamepad1.right_trigger > 0.7){
            drive = new Pose(
                    fw.calculate(drive.x)/2,
                    str.calculate(drive.y)/2,
                    drive.heading*headingAmount
            );
        }
        else{
            drive = new Pose(
                    fw.calculate(drive.x),
                    str.calculate(drive.y),
                    drive.heading*headingAmount
            );
        }

        double[] xy = robot.getXY();

        robot.loop(drive, drivetrain);
        robot.write(drivetrain);

        Pose2d pose = robot.localizer.getPose();
        telemetry.addData("x", pose.position.x);
        telemetry.addData("y", pose.position.y);
        telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.fieldOverlay().setStroke("#3F51B5");
        Drawing.drawRobot(packet.fieldOverlay(), pose);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);


        loopTime = loop;
        telemetry.update();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    private double joystickScalar(double num, double min) {
        return joystickScalar(num, min, 0.66, scalingFactor);
    }

    private double joystickScalar(double n, double m, double l, double a) {
        return Math.signum(n) * m
                + (1 - m) *
                (Math.abs(n) > l ?
                        Math.pow(Math.abs(n), Math.log(l / a) / Math.log(l)) * Math.signum(n) :
                        n / a);
    }
}