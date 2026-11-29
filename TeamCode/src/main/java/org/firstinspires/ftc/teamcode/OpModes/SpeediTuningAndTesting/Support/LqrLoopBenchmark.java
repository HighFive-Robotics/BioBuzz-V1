package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support;

import java.util.Arrays;

/** Fixed-capacity, allocation-free sampling. Sorting/report construction only happens after motion. */
public final class LqrLoopBenchmark {
    public static final int PERIOD = 0, DRIVE = 1, LOCALIZATION = 2, FOLLOWER = 3, DASHBOARD = 4, CONTROLLER_PERIOD = 5;
    private final double[][] samples;
    private int count;
    private boolean truncated;

    public LqrLoopBenchmark(int capacity) {
        if (capacity < 1) throw new IllegalArgumentException("Invalid benchmark capacity");
        samples = new double[6][capacity];
    }

    public void record(double period, double drive, double localization, double follower, double dashboard) {
        record(period, drive, localization, follower, dashboard, period);
    }

    public void record(double period, double drive, double localization, double follower, double dashboard, double controllerPeriod) {
        if (!Double.isFinite(period) || period <= 0 || !validCost(drive) || !validCost(localization)
                || !validCost(follower) || !validCost(dashboard) || !Double.isFinite(controllerPeriod) || controllerPeriod <= 0)
            throw new IllegalArgumentException("Invalid timing sample");
        if (count == samples[0].length) { truncated = true; return; }
        samples[PERIOD][count] = period; samples[DRIVE][count] = drive;
        samples[LOCALIZATION][count] = localization; samples[FOLLOWER][count] = follower;
        samples[DASHBOARD][count] = dashboard; samples[CONTROLLER_PERIOD][count++] = controllerPeriod;
    }

    private static boolean validCost(double value) { return Double.isFinite(value) && value >= 0; }
    public int count() { return count; }
    public boolean truncated() { return truncated; }

    public Summary summarize(int column) {
        double[] sorted = Arrays.copyOf(samples[column], count);
        Arrays.sort(sorted);
        return new Summary(sorted);
    }

    public static final class Summary {
        public final int count;
        public final double mean, median, p95, p99, maximum, minimum, seconds;
        private Summary(double[] sorted) {
            count = sorted.length;
            double sum = 0;
            for (double value : sorted) sum += value;
            seconds = sum;
            mean = count == 0 ? Double.NaN : sum / count;
            median = percentile(sorted, .5); p95 = percentile(sorted, .95); p99 = percentile(sorted, .99);
            minimum = count == 0 ? Double.NaN : sorted[0]; maximum = count == 0 ? Double.NaN : sorted[count - 1];
        }
        private static double percentile(double[] sorted, double p) {
            if (sorted.length == 0) return Double.NaN;
            double index = p * (sorted.length - 1);
            int low = (int) index, high = Math.min(low + 1, sorted.length - 1);
            return sorted[low] + (index - low) * (sorted[high] - sorted[low]);
        }
        public boolean repeatable() {
            return count >= 200 && seconds >= 3 && median >= .001 && median <= .1
                    && p95 <= median * 1.5 && p99 <= median * 2;
        }
    }

    /** Schur stability of the sampled two-state linear model with fixed K, not a hardware guarantee. */
    public static boolean stable(double kv, double ka, double kp, double kd, double dt) {
        if (!Double.isFinite(kv + ka + kp + kd + dt) || kv < 0 || ka <= 0 || kp <= 0 || kd < 0 || dt <= 0) return false;
        double decay = Math.exp(-dt * kv / ka);
        double a12 = kv < 1e-9 ? dt : -Math.expm1(-dt * kv / ka) * ka / kv;
        double b1 = kv < 1e-9 ? dt * dt / (2 * ka) : (dt - a12) / kv;
        double b2 = kv < 1e-9 ? dt / ka : -Math.expm1(-dt * kv / ka) / kv;
        double a = 1 - b1 * kp, b = a12 - b1 * kd, c = -b2 * kp, d = decay - b2 * kd;
        double trace = a + d, determinant = a * d - b * c;
        return 1 - determinant > 0 && 1 - trace + determinant > 0 && 1 + trace + determinant > 0;
    }

    public boolean stableAtObservedPeriods(double kv, double ka, double[] gains) {
        if (count == 0) return false;
        for (int i = 0; i < count; i++) if (!stable(kv, ka, gains[0], gains[1], samples[CONTROLLER_PERIOD][i])) return false;
        return true;
    }
}
