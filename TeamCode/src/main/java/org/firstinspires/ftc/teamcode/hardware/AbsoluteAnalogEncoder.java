package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.drive.drive.swerve.Angle;


@Config
public class AbsoluteAnalogEncoder {
    public static double DEFAULT_RANGE = 3.3;
    public static boolean VALUE_REJECTION = false;
    private final AnalogInput encoder;
    private double offset, analogRange;
    private boolean inverted;

    public AbsoluteAnalogEncoder(AnalogInput enc){
        this(enc, DEFAULT_RANGE);
    }
    public AbsoluteAnalogEncoder(AnalogInput enc, double aRange){
        encoder = enc;
        analogRange = aRange;
        offset = 0;
        inverted = false;
    }
    public AbsoluteAnalogEncoder zero(double off){
        offset = off;
        return this;
    }
    public AbsoluteAnalogEncoder setInverted(boolean invert){
        inverted = invert;
        return this;
    }
    public boolean getDirection() {
        return inverted;
    }

    private double pastPosition = 1;
    public double getCurrentPosition() {
        double pos = Angle.norm((!inverted ? 1 - getVoltage() / analogRange : getVoltage() / analogRange) * Math.PI*2 - offset);
        //checks for crazy values when the encoder is close to zero
        if(!VALUE_REJECTION || Math.abs(Angle.normDelta(pastPosition)) > 0.1 || Math.abs(Angle.normDelta(pos)) < 1) pastPosition = pos;
        return pastPosition;
    }


    public AnalogInput getEncoder() {
        return encoder;
    }


    public double getVoltage(){
        return encoder.getVoltage();
    }
}


 /* Adjusts the zero point for the absolute position register.
         * The absolute position of the sensor will always have a discontinuity (360 -> 0 deg) or (+180 -> -180)
         * and a hard-limited mechanism may have such a discontinuity in its functional range.
         * In which case use this config to move the discontinuity outside of the function range.       *********public class CANCoderConfiguration extends CustomParamConfiguration {

  */



//public  class EncoderImplementation implements AbsoluteEncoder {
//    private final AbsoluteAnalogEncoder encoder;
//
//    private EncoderImplementation(AbsoluteAnalogEncoder encoder) {
//        this.encoder = encoder;
//    }
//
//    @Override
//    public double getAbsoluteAngle() {
//        double angle = Math.toRadians(encoder.getAbsolutePosition());
//        angle %= 2.0 * Math.PI;
//        if (angle < 0.0) {
//            angle += 2.0 * Math.PI;
//        }
//
//        return angle;
//    }
//}