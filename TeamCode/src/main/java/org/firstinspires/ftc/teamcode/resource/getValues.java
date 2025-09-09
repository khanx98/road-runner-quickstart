package org.firstinspires.ftc.teamcode.resource;//package org.firstinspires.ftc.teamcode.resource;
//
//import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeRadians;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.arcrobotics.ftclib.command.CommandOpMode;
//import com.arcrobotics.ftclib.command.CommandScheduler;
//import com.arcrobotics.ftclib.command.WaitCommand;
//import com.arcrobotics.ftclib.controller.PIDFController;
//import com.arcrobotics.ftclib.gamepad.GamepadEx;
//import com.qualcomm.hardware.lynx.LynxModule;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
//import org.firstinspires.ftc.teamcode.hardware.Globals;
//import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
//
//import java.util.List;
//
//@Config
//@TeleOp(name = "GetValues")
//public class getValues extends CommandOpMode {
//
//    // TIMER RELATED
//    private ElapsedTime timer;
//    private double loopTime = 0;
//
//    // Define Subsystems
//    private final RobotHardware robot = RobotHardware.getInstance();
//    List<LynxModule> allHubs = null;
//
//    double shoulderpos = 0.86;
//    double rotatepos = 0.38;
//
//    double crankpos = 0.5;
//
//    double grippos = 0.6;
//
//    double hangerlockpos = 0.5;
//    double dronelockpos = 0.5;
//
//    double yawPose = 0.3635;
//    public static double yawoffset = 0.32;
//    int hanglift = 0;
//
//    int lifterpos = 0;
//    @Override
//    public void initialize() {
//        CommandScheduler.getInstance().reset();
//
//        //Change Globals
//        Globals.AUTO = false;
//        Globals.USING_IMU = true;
//        Globals.USE_WHEEL_FEEDFORWARD = false;
//
//        // Create Subsystem Objects
//        robot.init(hardwareMap, telemetry);
//
//        // Enable Robot
//        robot.enabled = true;
//
//        // For BlukRead
//        allHubs = hardwareMap.getAll(LynxModule.class);
//
//        for(LynxModule hub : allHubs) {
//            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
//        }
//
//        //Set all Values of Robot to Innit
//
//        // LOCK
//        robot.alignerGrip.setPosition(Globals.lockOpen);
//        // CRANK
//        robot.outakeCrank.setPosition(Globals.crankClose);
//        //GRIPPER
//        robot.grip.setPosition(Globals.gripPull);
//        // SHOULDER
//        setServoShoulder(shoulderpos);
//        sleep(500);
//        // ROTATE
//        robot.rotate.setPosition(rotatepos);
//        robot.grip.setPosition(grippos);
//    }
//
//    @Override
//    public void run() {
//        super.run();
//        if (timer == null) {
//            timer = new ElapsedTime();
//            robot.startIMUThread(this);
//        }
//
//        // Controls
//
//        // Pick and Place
//        if(gamepad1.dpad_up){
//            shoulderpos += 0.001;
//            setServoShoulder(shoulderpos);
//        }
//        else if(gamepad1.dpad_down){
//            shoulderpos -= 0.001;
//            setServoShoulder(shoulderpos);
//        }
//        if(gamepad1.left_bumper){
//            rotatepos += 0.001;
//            robot.rotate.setPosition(rotatepos);
//        }
//        if(gamepad1.right_bumper){
//            rotatepos -= 0.001;
//            robot.rotate.setPosition(rotatepos);
//        }
//        if(gamepad1.dpad_left){
//            grippos += 0.001;
//            robot.grip.setPosition(grippos);
//        }
//        if(gamepad1.dpad_right){
//            grippos -= 0.001;
//            robot.grip.setPosition(grippos);
//        }
//        if(gamepad1.a){
//            crankpos += 0.001;
//            robot.outakeCrank.setPosition(crankpos);
//        }
//        if(gamepad1.b){
//            crankpos -= 0.001;
//            robot.outakeCrank.setPosition(crankpos);
//        }
////        if(gamepad2.x){
////            hangerlockpos += 0.001;
////            robot.hangerLock.setPosition(hangerlockpos);
////        }
////        if(gamepad2.y){
////            hangerlockpos -= 0.001;
////            robot.hangerLock.setPosition(hangerlockpos);
////        }
//        if(gamepad1.start){
//            dronelockpos += 0.001;
//            robot.droneLock.setPosition(dronelockpos);
//        }
//        if(gamepad1.back){
//            dronelockpos -= 0.001;
//            robot.droneLock.setPosition(dronelockpos);
//        }
//        if(gamepad2.left_bumper){
//            hanglift += 5;
//            extendTo(hanglift,1);
//        }
//        if(gamepad2.right_bumper){
//            hanglift -= 5;
//            extendTo(hanglift,1);
//        }
//        if(gamepad2.a){
//            yawPose += 0.001;
//            setYaw(yawPose);
//        }
//        if(gamepad2.b){
//            yawPose -= 0.001;
//            setYaw(yawPose);
//        }
//        if(gamepad2.x){
//            lifterpos += 2;
//            extendLifter(lifterpos,1);
//        }
//        if(gamepad2.y){
//            lifterpos -= 2;
//            extendLifter(lifterpos,1);
//        }
//
//        // Print Looptime
//        double loop = System.nanoTime();
//        telemetry.addData("hz ", 1000000000 / (loop - loopTime));
//
//        // Get SubsystemStates
//        telemetry.addData("shoulderPos",shoulderpos);
//        telemetry.addData("rotatepos",rotatepos);
//        telemetry.addData("grippos",grippos);
//        telemetry.addData("crankpos",crankpos);
//        telemetry.addData("dronelock",dronelockpos);
//        telemetry.addData("hangerlock",hangerlockpos);
//        telemetry.addData("hangelifter",hanglift);
//        telemetry.addData("yawpose",yawPose);
//        telemetry.addData("lifterpose",lifterpos);
//        telemetry.addData("Hangercurrent",robot.hanger.getCurrent(CurrentUnit.AMPS));
//
//        for (LynxModule hub : allHubs) {
//            hub.clearBulkCache();
//        }
//
//        loopTime = loop;
//        telemetry.update();
//    }
//
//    public void setServoShoulder(double lefpos){
//        double rigpos=1-lefpos;
//        robot.leftServo.setPosition(lefpos+Globals.leftShoulderOffset);
//        robot.rightServo.setPosition(rigpos+Globals.rightShoulderOffset);
//    }
//    public void extendLifter(int targetPosition,double power){
//        robot.lifter.setTargetPosition(targetPosition);
//        robot.lifter.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        robot.lifter.setPower(power);
//    }
//    public void extendTo(int targetPosition,double power){
//        robot.hanger.setTargetPosition(targetPosition);
//        robot.hanger.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        robot.hanger.setPower(power);
//    }
//    public void setYaw(double yaw){
//        robot.leftServo.setPosition(yaw);
//        robot.rightServo.setPosition(yaw+yawoffset);
//    }
//}
