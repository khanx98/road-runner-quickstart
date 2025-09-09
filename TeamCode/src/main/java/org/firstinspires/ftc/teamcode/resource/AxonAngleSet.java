package org.firstinspires.ftc.teamcode.resource;



import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Config
@TeleOp(name="servo zero code")
public class AxonAngleSet extends LinearOpMode {
    Servo servo;
    Servo servo1;

    public static double pos=0.5;
    public static double pos1=0.5;
    @Override
    public void runOpMode() throws InterruptedException {

        servo = hardwareMap.get(
                ServoImplEx.class, "a");
        servo1 = hardwareMap.get(ServoImplEx.class, "a1");//COMMENT IF USING 1 SERVO

        waitForStart();
        while (opModeIsActive()) {

            boolean A1 = gamepad1.a;

            if(A1){
                servo.setPosition(0.5);
                servo1.setPosition(0.5);//0.5------>Zerox1f
            }

            if(gamepad1.b){
                servo.setPosition(1);
                servo1.setPosition(1);
            }

            if(gamepad1.start) {
                servo.setPosition(0);
                servo1.setPosition(0);//COMMENT IF USING 1 SERVO


            }

            if(gamepad1.x){
                servo.setPosition(pos);
                servo1.setPosition(pos1);//COMMENT IF USING 1 SERVO
            }

            if(gamepad1.y){
                servo.setPosition(pos1);
                servo1.setPosition(pos1); //COMMENT IF USING 1 SERVO
            }
            if(gamepad1.dpad_up){
                servo.setPosition(pos);
                servo1.setPosition(pos1);//COMMENT IF USING 1 SERVO
            }
            if(gamepad1.dpad_right){
                servo.setPosition(pos);
                servo1.setPosition(pos1);//COMMENT IF USING 1 SERVO
            }
            if(gamepad1.dpad_left){
                servo.setPosition(pos);
                servo1.setPosition(pos1);//COMMENT IF USING 1 SERVO
            }



            telemetry.addData("Servo Angle",servo.getPosition());
            telemetry.addData("Servo Angle dst",servo1.getPosition());

//dst towards 0

            telemetry.update();
        }
    }
}


//SERVO ERROR 0.045