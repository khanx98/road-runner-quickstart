package org.firstinspires.ftc.teamcode.updatedswerve;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands.DriveCommand;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SampleSwerveDrive;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.hardware.Globals;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.List;


//@Disabled
@Autonomous
public class PositionTest extends CommandOpMode {




    private ElapsedTime timer;
    private double loopTime = 0;
    private final RobotHardware robot = RobotHardware.getInstance();
    private SampleSwerveDrive drivetrain;
//    PinpointLocalizer localizer;

    //BULK READ
    List<LynxModule> allHubs = null;



    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();

        Globals.AUTO = true;
        Globals.USING_IMU = true;
        Globals.USE_WHEEL_FEEDFORWARD = false;

        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        robot.init(hardwareMap,new Pose2d(0,0,0));
        drivetrain = new SampleSwerveDrive(robot,hardwareMap,new Pose2d(0,0,0));
//        localizer= new PinpointLocalizer(hardwareMap,drivetrain.inchPerTick,new Pose2d(0,0,0));

        robot.enabled = true;

        allHubs = hardwareMap.getAll(LynxModule.class);

        for(LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        robot.localizer.setPose(new Pose2d(0,0,0));


        while (!isStarted()) {
            telemetry.addLine("auto in init");
            telemetry.update();
        }


    }

    @Override
    public void run() {
        super.run();
        if (timer == null) {
            timer = new ElapsedTime();
            robot.reset();
            robot.startIMUThread(this);
            robot.localizer.setPose(new Pose2d(0, 0, 0));

            schedule(
                    new SequentialCommandGroup(
                            new DriveCommand(drivetrain,robot.localizer,new Pose(24, 0, 0),100,2500, robot.getVoltage()),
                            new WaitCommand(3000),
                            new DriveCommand(drivetrain,robot.localizer,new Pose(24, 48, 0),100,2500, robot.getVoltage()),
                            new WaitCommand(3000)

                    )
            );
        }

        drivetrain.read();
        drivetrain.updateModules();
        drivetrain.write();
        robot.localizer.update();



        double loop = System.nanoTime();
        telemetry.addData("hz ", 1000000000 / (loop - loopTime));
        Pose2d pose = robot.localizer.getPose();
        telemetry.addData("x", pose.position.x);
        telemetry.addData("y", pose.position.y);
        telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
        loopTime = loop;
        telemetry.update();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

    }
}
