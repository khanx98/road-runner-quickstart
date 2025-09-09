package org.firstinspires.ftc.teamcode.teleop;


import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

@TeleOp(name = "Pinpoint Heading Test", group = "Debug")
public class PinpointHeadingTest extends OpMode {
    private PinpointLocalizer localizer;

    @Override
    public void init() {
        // inPerTick depends on your odometry setup
        double inPerTick = 1.0 / 8192.0;  // example: REV through-bore encoder (adjust to your encoder!)
        Pose2d initialPose = new Pose2d(0, 0, 0);

        localizer = new PinpointLocalizer(hardwareMap, inPerTick, initialPose);
    }

    @Override
    public void loop() {
        // Update localizer
//        localizer.update();

        // Get heading in radians
        double heading = localizer.getPose().heading.toDouble();  // Pose2d stores heading as Rotation2d
        double headT= localizer.driver.getHeading(AngleUnit.RADIANS);
        double head=localizer.getPose().heading.toDouble();

        // Print to Driver Station
        telemetry.addData("Heading (rad)", heading);
        telemetry.addData("HeadT (rad)", headT);
        telemetry.addData("HeadT (rad)", Math.toDegrees(headT));
        telemetry.addData("Head (rad)", head);
//        telemetry.addData("Heading (deg)", Math.toDegrees(heading));
        telemetry.update();
    }
}
