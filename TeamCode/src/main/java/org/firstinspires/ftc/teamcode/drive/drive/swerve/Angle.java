package org.firstinspires.ftc.teamcode.drive.drive.swerve;

public class Angle {
    private static final double TAU = Math.PI * 2;

    /** Returns angle clamped to [0, 2pi]. */
    public static double norm(double angle) {
        double modifiedAngle = angle;
        while (modifiedAngle < 0) {
            modifiedAngle += TAU;
        }
        while (modifiedAngle >= TAU) {
            modifiedAngle -= TAU;
        }
        return modifiedAngle;
    }

    /** Normalizes the angle delta to [-π, π]. */
    public static double normDelta(double angleDelta) {
        double modifiedAngleDelta = norm(angleDelta);

        if (modifiedAngleDelta > Math.PI) {
            modifiedAngleDelta -= TAU;
        }

        return modifiedAngleDelta;
    }
}
