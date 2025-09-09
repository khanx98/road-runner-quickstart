package org.firstinspires.ftc.teamcode.drive.drive.swerve;


public class Vector2d {
    public final double x;
    public final double y;

    public Vector2d() {
        this(0.0, 0.0);
    }

    public Vector2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    /** Factory method for polar coordinates */
    public static Vector2d polar(double r, double theta) {
        return new Vector2d(r * Math.cos(theta), r * Math.sin(theta));
    }

    public double norm() {
        return Math.sqrt(x * x + y * y);
    }

    public double angle() {
        return Angle.norm(Math.atan2(y, x));
    }

    public double angleBetween(Vector2d other) {
        return Math.acos((this.dot(other)) / (this.norm() * other.norm()));
    }

    public Vector2d plus(Vector2d other) {
        return new Vector2d(this.x + other.x, this.y + other.y);
    }

    public Vector2d minus(Vector2d other) {
        return new Vector2d(this.x - other.x, this.y - other.y);
    }

    public Vector2d times(double scalar) {
        return new Vector2d(this.x * scalar, this.y * scalar);
    }

    public Vector2d div(double scalar) {
        return new Vector2d(this.x / scalar, this.y / scalar);
    }

    public Vector2d unaryMinus() {
        return new Vector2d(-this.x, -this.y);
    }

    public double dot(Vector2d other) {
        return this.x * other.x + this.y * other.y;
    }

    public double distTo(Vector2d other) {
        return this.minus(other).norm();
    }

    public Vector2d projectOnto(Vector2d other) {
        return other.times((this.dot(other)) / (other.dot(other)));
    }

    public Vector2d rotated(double angle) {
        double newX = this.x * Math.cos(angle) - this.y * Math.sin(angle);
        double newY = this.x * Math.sin(angle) + this.y * Math.cos(angle);
        return new Vector2d(newX, newY);
    }

    public boolean epsilonEquals(Vector2d other) {
        return MathUtil.epsilonEquals(this.x, other.x) &&
                MathUtil.epsilonEquals(this.y, other.y);
    }

    @Override
    public String toString() {
        return String.format("(%.3f, %.3f)", x, y);
    }

    // Static helper methods to mimic Kotlin's operator extensions
    public static Vector2d times(double scalar, Vector2d vector) {
        return vector.times(scalar);
    }

    public static Vector2d div(double scalar, Vector2d vector) {
        return vector.div(scalar);
    }
}
