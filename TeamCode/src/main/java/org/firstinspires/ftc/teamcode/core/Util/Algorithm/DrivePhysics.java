package org.firstinspires.ftc.teamcode.core.Util.Algorithm;

/** Unit conversions and the zero-input stopping model; independent of robot hardware. */
public final class DrivePhysics {
    private DrivePhysics() { }

    public static double normalizedPower(double duty, double batteryVoltage, double referenceVoltage) {
        requireVoltage(batteryVoltage);
        requireVoltage(referenceVoltage);
        return duty * batteryVoltage / referenceVoltage;
    }

    /** Zero reference explicitly denotes old coefficients whose measurement voltage is unknown. */
    public static double dutyScale(double referenceVoltage, double batteryVoltage) {
        if (referenceVoltage == 0) return 1;
        requireVoltage(referenceVoltage);
        requireVoltage(batteryVoltage);
        return referenceVoltage / batteryVoltage;
    }

    private static void requireVoltage(double voltage) {
        if (!Double.isFinite(voltage) || voltage <= 0)
            throw new IllegalArgumentException("A finite positive battery/reference voltage is required");
    }

    /** Integral of vDot = -(kS*sign(v) + kV*v)/kA, preserving the direction of travel. */
    public static double stoppingDistance(double velocity, double kS, double kV, double kA) {
        if (!Double.isFinite(velocity) || !Double.isFinite(kS) || !Double.isFinite(kV)
                || !Double.isFinite(kA) || kS < 0 || kV < 0 || kA <= 0 || (kS == 0 && kV == 0))
            throw new IllegalArgumentException("Invalid stopping model");
        double speed = Math.abs(velocity), distance;
        if (kS == 0) distance = kA * speed / kV;
        else if (kV == 0) distance = kA * speed * speed / (2 * kS);
        else {
            double z = kV * speed / kS;
            // Avoid cancellation in z - log1p(z) near zero speed.
            double integral = z < 1e-4 ? z * z * (.5 - z / 3 + z * z / 4) : z - Math.log1p(z);
            distance = kA * kS / (kV * kV) * integral;
        }
        return Math.copySign(distance, velocity);
    }
}
