package frc.robot;

import edu.wpi.first.math.MathUtil;

public final class Utils {
    private Utils() {}

    public static double roundToPlaces(double value, int decimalPlaces) {
        double scale = Math.pow(10, decimalPlaces);
        return Math.round(value * scale) / scale;
    }

    public static double deadband(double value, double deadband) {
        return Math.abs(value) < deadband ? 0.0 : value;
    }

    public static double wrapHalfRotation(double rotations) {
        return MathUtil.inputModulus(rotations, -0.5, 0.5);
    }

    public static double clampMagnitude(double value, double maxMagnitude) {
        return MathUtil.clamp(value, -maxMagnitude, maxMagnitude);
    }
}
