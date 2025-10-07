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
import org.firstinspires.ftc.teamcode.drive.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.hardware.Globals;

import static java.lang.Math.*;

@Config
public class PurePursuitCommandTest extends CommandBase {

    public static double ALLOWED_TRANSLATIONAL_ERROR = 0.5;
    public static double ALLOWED_HEADING_ERROR = Math.toDegrees(5);

    public static double xP = 0.033;
    public static double xD = 0.07;
    public static double xF = 0;

    public static double yP = 0.033;
    public static double yD = 0.07;
    public static double yF = 0;

    public static double hP = 0.55;
    public static double hD = 0.25;
    public static double hF = 0;

    public static double max_power = 1;
    public static double max_heading = 0.5;

    private  Drivetrain drivetrain;
    private  Localizer localizer;
    private  PurePursuitPath purePursuitPath;
    private  double voltage;

    private ElapsedTime deadTimer;
    private ElapsedTime delayTimer;

    private Pose targetPose;
    private Pose endPose;

    private final PIDFController xController = new PIDFController(xP, 0, xD, xF);
    private final PIDFController yController = new PIDFController(yP, 0, yD, yF);
    private final PIDFController hController = new PIDFController(hP, 0.07, hD, hF);

    public PurePursuitCommandTest(Drivetrain drivetrain, Localizer localizer, PurePursuitPath path, double voltage) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        this.purePursuitPath = path;
        this.endPose = path.getEndPose();
        this.voltage = voltage;
    }

    @Override
    public void initialize() {
        Globals.USE_WHEEL_FEEDFORWARD = true;
        deadTimer = new ElapsedTime();
    }

    @Override
    public void execute() {
        Pose robotPose = fromPose2d(localizer.getPose());
        targetPose = purePursuitPath.update(robotPose);

        Pose powers = goToPosition(robotPose, targetPose);
        drivetrain.set(powers);
    }

    @Override
    public boolean isFinished() {
        Pose robotPose = fromPose2d(localizer.getPose());
        Pose error = targetPose.subtract(robotPose);

        boolean reached = ((Math.hypot(error.x, error.y) < ALLOWED_TRANSLATIONAL_ERROR)
                && (Math.abs(Math.toDegrees(error.heading)) < ALLOWED_HEADING_ERROR))
                && purePursuitPath.isFinished();

        if (reached && delayTimer == null) {
            delayTimer = new ElapsedTime();
        }
        if (!reached && delayTimer != null) {
            delayTimer.reset();
        }

        boolean delayed = delayTimer != null && delayTimer.milliseconds() > 200; // small delay at end
        return delayed || deadTimer.milliseconds() > 10000; // safety timeout
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.set(new Pose());
        Globals.USE_WHEEL_FEEDFORWARD = false;
    }

    // Same math as DriveCommand
    private Pose goToPosition(Pose robotPose, Pose targetPose) {
        Pose deltaPose = targetPose.subtract(robotPose);

        Pose powers = new Pose(
                xController.calculate(0, deltaPose.x),
                -yController.calculate(0, deltaPose.y),
                hController.calculate(0, deltaPose.heading) / 2
        );

        double x_rotated = (powers.x * Math.cos(robotPose.heading) - powers.y * Math.sin(robotPose.heading));
        double y_rotated = (powers.x * Math.sin(robotPose.heading) + powers.y * Math.cos(robotPose.heading));

        double x_power = -x_rotated < -max_power ? -max_power : Math.min(-x_rotated, max_power);
        double y_power = -y_rotated < -max_power ? -max_power : Math.min(-y_rotated, max_power);
        double heading_power = MathUtils.clamp(-powers.heading, -max_heading, max_heading);

        if (abs(x_power) < 0.01) x_power = 0;
        if (abs(y_power) < 0.01) y_power = 0;

        return new Pose(-y_power / voltage * 12, x_power / voltage * 12, -heading_power / voltage * 12);
    }

    private static Pose fromPose2d(Pose2d pose2d) {
        return new Pose(
                pose2d.position.x,
                pose2d.position.y,
                pose2d.heading.toDouble()
        );
    }
}
