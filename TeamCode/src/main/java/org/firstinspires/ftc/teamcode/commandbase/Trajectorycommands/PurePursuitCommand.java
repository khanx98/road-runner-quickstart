package org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands;


import static org.firstinspires.ftc.teamcode.drive.purepursuit.PurePursuitConfig.*;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Localizer;
import org.firstinspires.ftc.teamcode.drive.drive.Drivetrain;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.drive.purepursuit.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.drive.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;


@Config
public class PurePursuitCommand extends CommandBase {
    private final Drivetrain drivetrain;
    private final Localizer localizer;
    private final PurePursuitPath purePursuitPath;
    private final Pose endPose;


    private boolean PID = false;
    private boolean finished = false;

        public static PIDFController xController = new PIDFController(xP, xI, xD, 0);
        public static PIDFController yController = new PIDFController(yP, yI, yD, 0);
        public static PIDFController hController = new PIDFController(hP, hI, hD, 0);


    private RobotHardware robot = RobotHardware.getInstance();

    private ElapsedTime accelLimit;
    private final double ACCEL_LIMIT = 0.5; //Max Acc Limit

    private ElapsedTime timer;

    public PurePursuitCommand(PurePursuitPath purePursuitPath,Drivetrain drivetrain ) {
        this.drivetrain = drivetrain;
        this.localizer = robot.localizer;
        this.purePursuitPath = purePursuitPath;
        this.endPose = purePursuitPath.getEndPose();
    }
    public PurePursuitCommand(PurePursuitPath purePursuitPath,Drivetrain drivetrain,Localizer localizer ) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        this.purePursuitPath = purePursuitPath;
        this.endPose = purePursuitPath.getEndPose();
    }

    @Override
    public void execute() {


        if (accelLimit == null) accelLimit = new ElapsedTime();
        if (purePursuitPath.isFinished()) PID = true;

        Pose robotPose = fromPose2d(localizer.getPose());
        Pose targetPose = purePursuitPath.update(robotPose);

        if (PID && timer == null) {
            timer = new ElapsedTime();
        }

        if (PID && targetPose.subt(robotPose).toVec2D().magnitude() < PurePursuitConfig.ALLOWED_TRANSLATIONAL_ERROR
                && Math.abs(targetPose.subt(robotPose).heading) < PurePursuitConfig.ALLOWED_HEADING_ERROR) finished = true;


        if (targetPose.heading - robotPose.heading > Math.PI) targetPose.heading -= 2 * Math.PI;
        if (targetPose.heading - robotPose.heading < -Math.PI) targetPose.heading += 2 * Math.PI;

        double xPower = xController.calculate(robotPose.x, targetPose.x);
        double yPower = -yController.calculate(robotPose.y, targetPose.y);
        double hPower = hController.calculate(robotPose.heading, targetPose.heading);

        double x_rotated = xPower * Math.cos(robotPose.heading) - yPower * Math.sin(robotPose.heading);
        double y_rotated = xPower * Math.sin(robotPose.heading) + yPower * Math.cos(robotPose.heading);

        hPower = Range.clip(hPower, -MAX_ROTATIONAL_SPEED, MAX_ROTATIONAL_SPEED);
//        x_rotated = Range.clip(x_rotated, -MAX_TRANSLATIONAL_SPEED / X_GAIN, MAX_TRANSLATIONAL_SPEED / X_GAIN);
        x_rotated = Range.clip(x_rotated, -MAX_TRANSLATIONAL_SPEED , MAX_TRANSLATIONAL_SPEED );
        y_rotated = Range.clip(y_rotated, -MAX_TRANSLATIONAL_SPEED, MAX_TRANSLATIONAL_SPEED);

        drivetrain.set(new Pose(-x_rotated * X_GAIN, y_rotated, hPower).scale(Math.min(accelLimit.seconds() / ACCEL_LIMIT, 1)));
    }

    @Override
    public boolean isFinished() {
        return PID && finished || (timer != null && timer.milliseconds() > 2000);
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.set(new Pose());
    }



    // Converts Pose2d → Pose
    public static Pose fromPose2d(Pose2d pose2d) {
        return new Pose(
                pose2d.position.x,
                pose2d.position.y,
                pose2d.heading.toDouble()  // or getDegrees() if your Pose uses degrees
        );
    }
}
