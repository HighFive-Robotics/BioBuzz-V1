package org.firstinspires.ftc.teamcode.Core.Util.Algorithm;

public class LowPassFilter {

    private final double t;
    private final double logRetention;
    private double lastValue;

    public LowPassFilter(double t, double initialValue) {
        this.t = t;
        this.logRetention = Math.log1p(-t);
        this.lastValue = initialValue;
    }

    public double getValue(double rawValue) {
        if (Double.isNaN(rawValue)) {
            lastValue = 0;
            return 0;
        }
        double newValue = lastValue + t * (rawValue - lastValue);
        this.lastValue = newValue;
        return newValue;
    }

    public void resetFilter(double initialValue) {
        this.lastValue = initialValue;
    }

    /** Same response over elapsed time as alpha=t at the specified reference interval. */
    public double getValue(double rawValue, double dt, double referenceSeconds) {
        if (!Double.isFinite(dt) || dt <= 0 || !Double.isFinite(referenceSeconds) || referenceSeconds <= 0)
            throw new IllegalArgumentException("Filter intervals must be positive");
        if (!Double.isFinite(rawValue)) return lastValue;
        double alpha = t >= 1 ? 1 : t <= 0 ? 0 : -Math.expm1(logRetention * dt / referenceSeconds);
        lastValue += alpha * (rawValue - lastValue);
        return lastValue;
    }
}
