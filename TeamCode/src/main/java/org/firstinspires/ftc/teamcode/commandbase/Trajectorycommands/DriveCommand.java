package org.firstinspires.ftc.teamcode.commandbase.Trajectorycommands;

import androidx.core.math.MathUtils;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Localizer;
import org.firstinspires.ftc.teamcode.drive.drive.Drivetrain;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.hardware.Globals;
import org.firstinspires.ftc.teamcode.hardware.Location;

@Config
public class DriveCommand extends CommandBase {
//    public static double ALLOWED_TRANSLATIONAL_ERROR = 0.1;
//    public static double ALLOWED_HEADING_ERROR = Math.toDegrees(0.5);

    public static double ALLOWED_TRANSLATIONAL_ERROR = 0.5;
    public static double ALLOWED_HEADING_ERROR = Math.toDegrees(5);

    // Todo SAFE
//    public static double xP = 0.03;//0.05;//0.039 // 0.024
//    public  static double xD = 0.03;//0.02; // 0.34
//    public static double xF = 0;
//
//    public static double yP = 0.03;//0.02 for da
//    public static double yD = 0.03;
//    public static double yF = 0;
//
//    public static double hP = 0.45;//0.45
//    public static double hD = 0.07;
//    public static double hF = 0;

    public static double xP = 0.033;//0.05;//0.039 // 0.024
    public  static double xD = 0.07;//0.02; // 0.34
    public static double xF = 0;

    public static double yP = 0.033;//0.02 for da
    public static double yD = 0.07;
    public static double yF = 0;

//    public static double yP = 0.0;//0.02 for da
//    public static double yD = 0.0;
//    public static double yF = 0;

    public static double hP = 0.55;//0.45
    public static double hD = 0.25;
    public static double hF = 0;

    public static PIDFController xController = new PIDFController(xP, 0, xD, xF);
    public static PIDFController yController = new PIDFController(yP, 0, yD, yF);
    public static PIDFController hController = new PIDFController(hP, 0.07, hD, hF); //ki 0.04 og best

    PIDFController xControllertest = null;
    PIDFController yControllertest = null;
    PIDFController hControllertest=null;

    public static double max_power = 1;
    public static double max_heading = 0.5;//0.5og

    Drivetrain drivetrain;
    Localizer localizer;
    Pose targetPose;
    ElapsedTime deadTimer;

    private final double ms;
    private final double delay;
    private ElapsedTime delayTimer;

    private final double v;

    public DriveCommand(Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
            this.targetPose = targetPose;
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;
    }

    public DriveCommand(Location Alliance, Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        if(Alliance == Location.BLUE){
            this.targetPose = targetPose;
        }
        else{
            this.targetPose = Pose.swapSign(targetPose);
        }
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;
    }
    public DriveCommand(Location Alliance, double hp, double hd, Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        if(Alliance == Location.BLUE){
            this.targetPose = targetPose;
        }
        else{
            this.targetPose = Pose.swapSign(targetPose);
        }
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;

        this.hControllertest = new PIDFController(hp, 0.07, hd, 0);;
    }

    public DriveCommand(Location Alliance, Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage, double kp, double kd) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        if(Alliance == Location.BLUE){
            this.targetPose = targetPose;
        }
        else{
            this.targetPose = Pose.swapSign(targetPose);
        }
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;

        xControllertest = new PIDFController(kp, 0.0, kd, 0);//i 0.02
        yControllertest = new PIDFController(kp, 0.0, kd, 0);
    }
    public DriveCommand(Location Alliance, Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage, double kp, double kd, double ki) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        if(Alliance == Location.BLUE){
            this.targetPose = targetPose;
        }
        else{
            this.targetPose = Pose.swapSign(targetPose);
        }
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;

        xControllertest = new PIDFController(kp, ki, kd, 0);//i 0.02
        yControllertest = new PIDFController(kp, ki, kd, 0);
    }

    public DriveCommand(Location Alliance, double hp, double hd, Drivetrain drivetrain, Localizer localizer, Pose targetPose, double delay, double dead, double voltage, double kp, double kd) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        if(Alliance == Location.BLUE){
            this.targetPose = targetPose;
        }
        else{
            this.targetPose = Pose.swapSign(targetPose);
        }
        this.ms = dead;
        this.delay = delay;
        this.v = voltage;

        this.hControllertest = new PIDFController(hp, 0.07, hd, 0);
        xControllertest = new PIDFController(kp, 0.02, kd, 0);
        yControllertest = new PIDFController(kp, 0.02, kd, 0);
    }

    @Override
    public void initialize(){
        Globals.USE_WHEEL_FEEDFORWARD = true;
    }

    @Override
    public void execute() {
        if (deadTimer == null) {
            deadTimer = new ElapsedTime();
        }

        Pose powers = goToPosition(fromPose2d(localizer.getPose()), targetPose);
        drivetrain.set(powers);
    }

    @Override
    public boolean isFinished() {
        Pose error = targetPose.subtract(fromPose2d(localizer.getPose()));

        boolean reached = ((Math.hypot(error.x, error.y) < ALLOWED_TRANSLATIONAL_ERROR) && (Math.abs(error.heading) < ALLOWED_HEADING_ERROR));

        if (reached && delayTimer == null) {
            delayTimer = new ElapsedTime();
        }
        if (!reached && delayTimer != null) {
            delayTimer.reset();
        }

        boolean delayed = delayTimer != null && delayTimer.milliseconds() > delay;
        return (deadTimer.milliseconds() > ms) || delayed;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.set(new Pose());
        Globals.USE_WHEEL_FEEDFORWARD = false;
    }

    private static Pose relDistanceToTarget(Pose robot, Pose target) {
        return target.subtract(robot);
    }

    public Pose powers;
    public Pose goToPosition(Pose robotPose, Pose targetPose) {
        Pose deltaPose = relDistanceToTarget(robotPose, targetPose);
        try{
            powers = new Pose(
                    xControllertest.calculate(0, deltaPose.x),
                    -yControllertest.calculate(0, deltaPose.y),
                    hController.calculate(0, deltaPose.heading)/2
            );
        }
        catch (Exception e){
            powers = new Pose(
                    xController.calculate(0, deltaPose.x),
                    -yController.calculate(0, deltaPose.y),
                    hController.calculate(0, deltaPose.heading)/2
            );
        }
        double x_rotated = (powers.x * Math.cos(robotPose.heading) - powers.y * Math.sin(robotPose.heading));
        double y_rotated = (powers.x * Math.sin(robotPose.heading) + powers.y * Math.cos(robotPose.heading));
        double x_power = -x_rotated < -max_power ? -max_power :
                Math.min(-x_rotated, max_power);
        double y_power;
        if (-y_rotated < -max_power) y_power = -max_power;
        else y_power = Math.min(-y_rotated, max_power);
        double heading_power = MathUtils.clamp(-powers.heading, -max_heading, max_heading);

        if(Math.abs(x_power) < 0.01) x_power = 0;
        if(Math.abs(y_power) < 0.01) y_power = 0;

        return new Pose(-y_power / v * 12, x_power / v * 12, -heading_power / v * 12);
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