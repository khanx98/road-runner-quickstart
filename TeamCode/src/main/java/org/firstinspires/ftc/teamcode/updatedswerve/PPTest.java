package org.firstinspires.ftc.teamcode.updatedswerve;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands.DriveCommand;
import org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands.PurePursuitCommand;
import org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands.PurePursuitCommandTest;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SampleSwerveDrive;
import org.firstinspires.ftc.teamcode.drive.geometry.Point;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.drive.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.drive.purepursuit.Waypoint;
import org.firstinspires.ftc.teamcode.hardware.Globals;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.List;


//@Disabled
@Autonomous
public class PPTest extends CommandOpMode {



    public double r=12;

    private ElapsedTime timer;
    private double loopTime = 0;
    private final RobotHardware robot = RobotHardware.getInstance();
    private SampleSwerveDrive drivetrain;


    //BULK READ
    List<LynxModule> allHubs = null;
    PurePursuitPath depositPath = new PurePursuitPath(
            new Waypoint(new Point(0,0), 12),
//                new Waypoint(new Point(16, -18.5), 12),
//                new Waypoint(DEPOSIT, 12)
            new Waypoint(new Pose(0,30 , 0),12)
    );

    PurePursuitPath purplePath = new PurePursuitPath(
            new Waypoint(new Point(-42,-60), 12),
//                new Waypoint(new Point(16, -18.5), 12),
//                new Waypoint(DEPOSIT, 12)
            new Waypoint(new Pose(-60,-30 , -Math.PI/2),12)
    );

    PurePursuitPath toNearInitPath = new PurePursuitPath(
            new Waypoint(new Point(-60,-30), 12),
//                new Waypoint(new Point(16, -18.5), 12),
//                new Waypoint(DEPOSIT, 12)
            new Waypoint(new Pose(-42,-59 , -Math.PI/2),12)
    );
    PurePursuitPath NearInitBackdropPath = new PurePursuitPath(
            new Waypoint(new Point(-42,-59), 12),
//                new Waypoint(new Point(16, -18.5), 12),
//                new Waypoint(DEPOSIT, 12)
            new Waypoint(new Pose(20,-56 , -Math.PI/2),12)
    );
    PurePursuitPath BackdropPath = new PurePursuitPath(
            new Waypoint(new Point(20,-56), 12),
//                new Waypoint(new Point(16, -18.5), 12),
//                new Waypoint(DEPOSIT, 12)
            new Waypoint(new Pose(45,-20, -Math.PI/2),12)
    );

    PurePursuitPath FullCirclePath = new PurePursuitPath(
            new Waypoint(new Pose(40, 0, Math.PI / 2), 10),
            new Waypoint(new Pose(28, 28, Math.PI / 4), 10),
            new Waypoint(new Pose(0, 40, 0), 10),
            new Waypoint(new Pose(-28, 28, -Math.PI / 4), 10),
            new Waypoint(new Pose(-40, 0, -Math.PI / 2), 10),
            new Waypoint(new Pose(-28, -28, -3 * Math.PI / 4), 10),
            new Waypoint(new Pose(0, -40, Math.PI), 10),
            new Waypoint(new Pose(28, -28, 3 * Math.PI / 4), 10),
            new Waypoint(new Pose(40, 0, Math.PI / 2), 10)
    );

    Pose2d startPose=new Pose2d(40, 0, Math.PI / 2);

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();

        Globals.AUTO = true;
        Globals.USING_IMU = true;
        Globals.USE_WHEEL_FEEDFORWARD = false;

        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        robot.init(hardwareMap,startPose);
        drivetrain = new SampleSwerveDrive(robot,hardwareMap,startPose);

        robot.enabled = true;

        allHubs = hardwareMap.getAll(LynxModule.class);

        for(LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        robot.localizer.setPose(startPose);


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
            robot.localizer.setPose(startPose);

            schedule(
                    new SequentialCommandGroup(
                            new PurePursuitCommandTest(drivetrain,robot.localizer,FullCirclePath,robot.getVoltage()),
                            new WaitCommand(3000)
//                            new PurePursuitCommandTest(drivetrain,robot.localizer,purplePath,robot.getVoltage()),
//                            new PurePursuitCommandTest(drivetrain,robot.localizer,toNearInitPath,robot.getVoltage()),
//                            new PurePursuitCommandTest(drivetrain,robot.localizer,NearInitBackdropPath,robot.getVoltage()),
//                            new PurePursuitCommandTest(drivetrain,robot.localizer,BackdropPath,robot.getVoltage())
//                            new DriveCommand(drivetrain,robot.localizer,new Pose(24, 48, 0),100,2500, robot.getVoltage()),
//                            new WaitCommand(3000)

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
