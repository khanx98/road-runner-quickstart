package org.firstinspires.ftc.teamcode.teleop;


import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

@TeleOp(name = "Pinpoint Heading Test", group = "Debug")
public class PinpointHeadingTest extends OpMode {
    private PinpointLocalizer localizer;

    public  static  double inPerTick=0.001979 ;
    public  static  double wheelDiaInch=1.25;
    public  static  double ticksPerRev=2000;
    public  static  double gearRatio=1;

    @Override
    public void init() {
        // inPerTick depends on your odometry setup
//        double inPerTick = 0.00;  // example: REV through-bore encoder (adjust to your encoder!)
        Pose2d initialPose = new Pose2d(0, 0, 0);

        localizer = new PinpointLocalizer(hardwareMap, inPerTick, initialPose);

    }

    @Override
    public void loop() {
        // Update localizer
        if(gamepad1.a){
            localizer.driver.resetPosAndIMU();
        }

        double inPerTic=calculateInPerTick(wheelDiaInch,ticksPerRev,gearRatio);
        // Get heading in radians
        double headT= localizer.driver.getHeading(AngleUnit.RADIANS);
        double xPos= localizer.driver.getPosition().getX(DistanceUnit.INCH);
        double yPos= localizer.driver.getPosition().getY(DistanceUnit.INCH);

        localizer.update();


        // Print to Driver Station

        telemetry.addData("HeadT (rad)", headT);
        telemetry.addData("HeadT (Degree)", Math.toDegrees(headT));
        telemetry.addData("X POS ", xPos);
        telemetry.addData("Y POS ", yPos);
        telemetry.addData("inPerTick ",inPerTick );
//        telemetry.addData("xpos",localizer.driver.getEncoderX());
//        telemetry.addData("xpos",localizer.driver.getEncoderX()*inPerTic);

        telemetry.addData("XPOS",localizer.getPose().position.x);
        telemetry.addData("YPOS",localizer.getPose().position.y);

        telemetry.update();
    }

    /**
     * Calculates inches per encoder tick for goBILDA odometry pods.
     *
     * @param wheelDiameterIn    diameter of the odometry wheel in inches (e.g., 2.0 for goBILDA pods)
     * @param ticksPerRev        encoder ticks per revolution (e.g., 2000 for goBILDA Pinpoint)
     * @param gearRatio          gear ratio between wheel and encoder (usually 1.0 if direct drive)
     * @return                   inches traveled per encoder tick
     */
    public static double calculateInPerTick(double wheelDiameterIn, double ticksPerRev, double gearRatio) {
        double wheelCircumference = Math.PI * wheelDiameterIn;
        double effectiveTicksPerRev = ticksPerRev * gearRatio;
        return wheelCircumference / effectiveTicksPerRev;
    }
}
