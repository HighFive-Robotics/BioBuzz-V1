package org.firstinspires.ftc.teamcode.Core.Util.Math;

public final class Interpolation {
    private Interpolation() {}

    public static double hermite(double[] x, double[] y, double[] m, double t) {
        int n = x.length;
        if (n == 0 || Double.isNaN(t)) return Double.NaN;
        if (t <= x[0]) return y[0];
        if (t >= x[n - 1]) return y[n - 1];
        int i = 0;
        while (t > x[i + 1]) i++;
        double h = x[i + 1] - x[i], s = (t - x[i]) / h;
        double h00 = (1 + 2 * s) * (1 - s) * (1 - s), h10 = s * (1 - s) * (1 - s);
        double h01 = s * s * (3 - 2 * s), h11 = s * s * (s - 1);
        return h00 * y[i] + h10 * h * m[i] + h01 * y[i + 1] + h11 * h * m[i + 1];
    }

    public static double linear(double[] x, double[] y, double t) {
        int n = x.length;
        if (n == 0 || Double.isNaN(t)) return Double.NaN;
        if (t <= x[0]) return y[0];
        if (t >= x[n - 1]) return y[n - 1];
        int i = 0;
        while (t > x[i + 1]) i++;
        return y[i] + (y[i + 1] - y[i]) * (t - x[i]) / (x[i + 1] - x[i]);
    }

    public static boolean inRange(double[] x, double t) {
        return x.length > 0 && t >= x[0] && t <= x[x.length - 1];
    }
}