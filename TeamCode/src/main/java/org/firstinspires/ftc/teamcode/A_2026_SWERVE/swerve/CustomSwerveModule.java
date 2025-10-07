package org.firstinspires.ftc.teamcode.A_2026_SWERVE.swerve;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeRadians;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.drive.drive.swerve.Vector2d;
import org.firstinspires.ftc.teamcode.hardware.AbsoluteAnalogEncoder;

import java.util.Locale;

@Config
public class CustomSwerveModule {
    // PID coefficients
    public static double P = 0.4, I = 0, D = 0.15;
    public static double K_STATIC = 0.03;

    // Limits
    public static double MAX_SERVO = 1.0, MAX_MOTOR = 1.0;
    public static boolean MOTOR_FLIPPING = true;

    // Physical constants
    public static double WHEEL_RADIUS = 1.3475; // in
    public static double GEAR_RATIO = 1.0 / 11.24;
    public static final double TICKS_PER_REV = 28;

    private final DcMotorEx motor;
    private final CRServo servo;
    private final AbsoluteAnalogEncoder encoder;
    private final PIDFController rotationController;

    private double target = 0.0;
    private double position = 0.0;
    private boolean wheelFlipped = false;

    public static double zeroCorrection = 1.0;

    public double lastMotorPower = 0.0;

    public CustomSwerveModule(DcMotorEx m, CRServo s, AbsoluteAnalogEncoder e) {
        motor = m;
        MotorConfigurationType cfg = motor.getMotorType().clone();
        cfg.setAchieveableMaxRPMFraction(MAX_MOTOR);
        motor.setMotorType(cfg);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        servo = s;
        ((CRServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500, 5000));

        encoder = e;
        rotationController = new PIDFController(P, I, D, 0);
    }

    public CustomSwerveModule(HardwareMap hw, String mName, String sName, String eName) {
        this(hw.get(DcMotorEx.class, mName),
                hw.get(CRServo.class, sName),
                new AbsoluteAnalogEncoder(hw.get(AnalogInput.class, eName)));
    }

    public double read() {
        position = encoder.getCurrentPosition() * zeroCorrection;
        return position;
    }

    public void update() {
        rotationController.setPIDF(P, I, D, 0);
        double current = getModuleRotation();
        double targetRot = getTargetRotation();

        double error = normalizeRadians(targetRot - current);

        if (MOTOR_FLIPPING && Math.abs(error) > Math.PI / 2) {
            targetRot = normalizeRadians(targetRot - Math.PI);
            wheelFlipped = true;
        } else {
            wheelFlipped = false;
        }

        error = normalizeRadians(targetRot - current);

        double power = Range.clip(rotationController.calculate(0, error), -MAX_SERVO, MAX_SERVO);
        if (Double.isNaN(power)) power = 0;

        double staticComp = (Math.abs(error) > 0.02 ? K_STATIC : 0) * Math.signum(power);
        servo.setPower(power + staticComp);
    }

    public void setTargetRotation(double t) {
        target = normalizeRadians(t);
    }

    public void setMotorPower(double power) {
        if (wheelFlipped) power *= -1;
        lastMotorPower = power;
        motor.setPower(power);
    }

    public double getTargetRotation() {
        return normalizeRadians(target - Math.PI);
    }

    public double getModuleRotation() {
        return normalizeRadians(position - Math.PI);
    }

    public String getTelemetry(String name) {
        return String.format(Locale.ENGLISH,
                "%s: Flipped=%b | Curr=%.2f° | Target=%.2f° | FlipMod=%d | MtrPwr=%.2f | MtrCur=%.2fA",
                name, wheelFlipped,
                Math.toDegrees(getModuleRotation()),
                Math.toDegrees(getTargetRotation()),
                flipModifier(), lastMotorPower, getCurrent());
    }

    public double getCurrent() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    public int flipModifier() {
        return wheelFlipped ? -1 : 1;
    }

    public void setMode(DcMotor.RunMode runMode) { motor.setMode(runMode); }
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) { motor.setZeroPowerBehavior(behavior); }
    public void setPIDFCoefficients(DcMotor.RunMode runMode, PIDFCoefficients coeffs) { motor.setPIDFCoefficients(runMode, coeffs); }

    public double getServoPower() { return servo.getPower(); }
    public double getWheelPosition() { return encoderTicksToInches(motor.getCurrentPosition()); }
    public double getWheelVelocity() { return encoderTicksToInches(motor.getVelocity()); }

    public SwerveModuleState asState() { return new SwerveModuleState(this); }

    public double encoderTicksToInches(double ticks) {
        return (2 * Math.PI * WHEEL_RADIUS) * GEAR_RATIO * ticks / TICKS_PER_REV;
    }

    // Inner state class
    public static class SwerveModuleState {
        private final CustomSwerveModule module;
        private double wheelPos, podRot;

        public SwerveModuleState(CustomSwerveModule m) {
            module = m;
            wheelPos = 0;
            podRot = 0;
        }

        public SwerveModuleState update() {
            return setState(-module.getWheelPosition(), module.getModuleRotation());
        }

        public SwerveModuleState setState(double wheel, double pod) {
            wheelPos = wheel;
            podRot = pod;
            return this;
        }

        public Vector2d calculateDelta() {
            double oldWheel = wheelPos;
            update();
            return Vector2d.polar(wheelPos - oldWheel, podRot);
        }
    }
}
