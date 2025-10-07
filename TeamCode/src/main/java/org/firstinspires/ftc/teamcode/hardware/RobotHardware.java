package org.firstinspires.ftc.teamcode.hardware;

import static org.firstinspires.ftc.teamcode.drive.drive.swerve.SwerveDrivetrain.inchPerTick;

import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SampleSwerveDrive;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.drive.geometry.Pose;
import org.firstinspires.ftc.teamcode.drive.localizer.SwervePinpoinLocalizer;
import org.firstinspires.ftc.vision.VisionPortal;
import org.openftc.easyopencv.OpenCvCamera;

import javax.annotation.concurrent.GuardedBy;

public class RobotHardware {


    ///////////////////////////////////////////////

    public MotorEx liftLeft;
    public MotorEx liftRight;
    public MotorEx extension;

    public DcMotorEx frontLeftMotor;
    public DcMotorEx frontRightMotor;
    public DcMotorEx backLeftMotor;
    public DcMotorEx backRightMotor;

    public CRServo frontLeftServo;
    public CRServo frontRightServo;
    public CRServo backLeftServo;
    public CRServo backRightServo;

    public AnalogInput frontLeftEncoder;
    public AnalogInput frontRightEncoder;
    public AnalogInput backLeftEncoder;
    public AnalogInput backRightEncoder;

   //TODO ENCODER PODS
    public Motor.Encoder parallelPod;
    public Motor.Encoder perpindicularPod;

    private final Object imuLock = new Object();

    private VisionPortal visionPortal;


    //TODO IMU TO BE USE
    @GuardedBy("imuLock")
    public PinpointLocalizer localizer;
    private Thread imuThread;
    private double imuAngle = 0;
    private double imuOffset = 0;
    private double voltage = 0.0;
    private ElapsedTime voltageTimer;


    public OpenCvCamera backCamera;



    private static RobotHardware instance = null;  // ref variable to use robot hardware

    public boolean enabled;                          //boolean to return instance if robot is enabled.

    private HardwareMap hardwareMap;

    public static RobotHardware getInstance() {
        if (instance == null) {
            instance = new RobotHardware();
        }
        instance.enabled = true;
        return instance;
    }

    public void init(HardwareMap hardwareMap, Pose2d initialPose) {
        this.hardwareMap = hardwareMap;
        if (Globals.USING_IMU) {
            synchronized (imuLock) {
                // Retrieve the IMU from the hardware map
                localizer=new PinpointLocalizer(hardwareMap,inchPerTick,initialPose);
                localizer.driver.resetPosAndIMU();
            }
        }

        voltageTimer = new ElapsedTime();



//        //TODO HARDWARE MAP FOR NEWSUBSYSTREM MOTORS
//        //DcMotor
//        lifter = hardwareMap.get(DcMotorEx.class, "lifter");
//        lifter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
////        lifter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        hanger = hardwareMap.get(DcMotorEx.class, "hanger");
//
//
//        //Used MotorEx so icant directly set the direction
//        lifter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        hanger.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        lifter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        hanger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        lifter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        //Enc for above motors
//        liftterEnc = new MotorEx(hardwareMap, "lifter").encoder;
//        hangerEnc = new MotorEx(hardwareMap, "hanger").encoder;

        //TODO SETTING UP DIRECTIONS AND MOTORS ENCODERS\
//        lifter.setDirection(DcMotorSimple.Direction.REVERSE);
//        hanger.setDirection(DcMotorSimple.Direction.REVERSE);


        //Servos
//        grip = hardwareMap.get(Servo.class, "grip");
//        gripAnalog=hardwareMap.get(AnalogInput.class,"gripAnalog");




        //////////////////////////////////////////////////////////////////////////////////

//        liftLeft = new MotorEx(hardwareMap, "motorLiftLeft");
//        liftLeft.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        liftRight = new MotorEx(hardwareMap, "motorLiftRight");
//        liftRight.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        extension = new MotorEx(hardwareMap, "extension");
//        extension.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        extension.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "lfm");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "rfm");

        backLeftMotor = hardwareMap.get(DcMotorEx.class, "lbm");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "rbm");

        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftServo = hardwareMap.get(CRServo.class, "lfs");
        frontRightServo = hardwareMap.get(CRServo.class, "rfs");
        backLeftServo = hardwareMap.get(CRServo.class, "lbs");
        backRightServo = hardwareMap.get(CRServo.class, "rbs");

        frontLeftServo.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightServo.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftServo.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightServo.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftEncoder = hardwareMap.get(AnalogInput.class, "lfe");
        frontRightEncoder = hardwareMap.get(AnalogInput.class, "rfe");
        backLeftEncoder = hardwareMap.get(AnalogInput.class, "lbe");
        backRightEncoder = hardwareMap.get(AnalogInput.class, "rbe");

//        liftEncoder = new MotorEx(hardwareMap, "frontLeftMotor").encoder;
//        liftEncoder.setDirection(Motor.Direction.REVERSE);
//        intakeEncoder = new MotorEx(hardwareMap, "frontRightMotor").encoder;
//
//        parallelPod = new MotorEx(hardwareMap, "lfm").encoder;
////        parallelPod.setDirection(Motor.Direction.REVERSE);
//        perpindicularPod = new MotorEx(hardwareMap, "lbm").encoder;
//        perpindicularPod.setDirection(Motor.Direction.REVERSE);


//        if (Globals.AUTO) {
//            sleeveDetection = new SleeveDetection();
//            backCamera = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "Webcam 1"));
//            backCamera.setPipeline(sleeveDetection);
//            backCamera.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
//                @Override
//                public void onOpened() {
//                    backCamera.startStreaming(320, 240, OpenCvCameraRotation.UPRIGHT);
//                }
//
//                @Override
//                public void onError(int errorCode) {
//                }
//            });
//        }
        voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
    }




    public void loop(Pose drive, SwerveDrivetrain drivetrain) {
        try {
            if (drive != null) {
                drivetrain.set(drive);
            }
            drivetrain.updateModules();
        } catch (Exception ignored) {
        }

        if (voltageTimer.seconds() > 5) {
            voltageTimer.reset();
            voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        }
    }   public void loop(Pose drive, SampleSwerveDrive drivetrain) {
        try {
            if (drive != null) {
                drivetrain.set(drive);
                localizer.update(); //TODO LOCALIZER UPDATE
            }
            drivetrain.updateModules();
        } catch (Exception ignored) {
        }

        if (voltageTimer.seconds() > 5) {
            voltageTimer.reset();
            voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        }
    }




    public void read(SwerveDrivetrain drivetrain) {


        try {
            drivetrain.read();

        } catch (Exception ignored) {
        }
    }




    public void write(SwerveDrivetrain drivetrain) {

        try {
            drivetrain.write();

        } catch (Exception ignored) {
        }
    }  public void read(SampleSwerveDrive drivetrain) {


        try {
            drivetrain.read();

        } catch (Exception ignored) {
        }
    }




    public void write(SampleSwerveDrive drivetrain) {

        try {
            drivetrain.write();

        } catch (Exception ignored) {
        }
    }

    public void reset() {
        try {
//            intakeEncoder.reset();
//            liftEncoder.reset();
//            parallelPod.reset();
//            perpindicularPod.reset();
//            localizer.setPose(new Pose2d(0,0,0));
        } catch (Exception e) {

        }
//        imuOffset = imu.getAngularOrientation().firstAngle;  //og
//        imuOffset=imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.XYZ, AngleUnit.RADIANS).firstAngle;
//        imuOffset=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        imuAngle=localizer.driver.getHeading(AngleUnit.RADIANS);

    }

//    public void clearBulkCache() {
//
//
//        PhotonCore.CONTROL_HUB.clearBulkCache();
//    }

    public double getAngle() {
        return imuAngle - imuOffset;
    }

    public void startIMUThread(LinearOpMode opMode) {
        if (Globals.USING_IMU) {
            imuThread = new Thread(() -> {
                while (!opMode.isStopRequested() && opMode.opModeIsActive()) {
                    synchronized (imuLock) {
//                        imuAngle = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.XYZ, AngleUnit.RADIANS).firstAngle;
//                        imuAngle=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

                        imuAngle=localizer.driver.getHeading(AngleUnit.RADIANS);
//                        imuAngle=localizer.getPose().heading.toDouble();

                        //INTRINSIC -FO
                    }
                }
            });
            imuThread.start();
        }
    }

    public  double[] getXY() {
        double x = localizer.getPose().position.x;
        double y = localizer.getPose().position.y;
        return new double[] { x, y };
    }


    public void stopCameraStream() {
        backCamera.closeCameraDeviceAsync(() -> System.out.println("Stopped Back Camera"));
    }

    public double getVoltage() {
        return voltage;
    }


    public VisionPortal.CameraState getCameraState() {
        if (visionPortal != null) return visionPortal.getCameraState();
        return null;
    }

}