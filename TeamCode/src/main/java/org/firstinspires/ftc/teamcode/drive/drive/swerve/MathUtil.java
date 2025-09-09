package org.firstinspires.ftc.teamcode.drive.drive.swerve;


import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class MathUtil {
    private static final double EPSILON = 1e-6;

    /**
     * Returns the real solutions to the quadratic ax^2 + bx + c.
     */
    public static List<Double> solveQuadratic(double a, double b, double c) {
        double disc = b * b - 4 * a * c;

        if (epsilonEquals(disc, 0.0)) {
            List<Double> solutions = new ArrayList<>();
            solutions.add(-b / (2 * a));
            return solutions;
        } else if (disc > 0.0) {
            List<Double> solutions = new ArrayList<>();
            solutions.add((-b + Math.sqrt(disc)) / (2 * a));
            solutions.add((-b - Math.sqrt(disc)) / (2 * a));
            return solutions;
        } else {
            return Collections.emptyList();
        }
    }

    /**
     * Equivalent to Kotlin's `epsilonEquals` infix extension.
     * Checks if two doubles are equal within EPSILON tolerance.
     */
    public static boolean epsilonEquals(double a, double b) {
        return Math.abs(a - b) < EPSILON;
    }
}
