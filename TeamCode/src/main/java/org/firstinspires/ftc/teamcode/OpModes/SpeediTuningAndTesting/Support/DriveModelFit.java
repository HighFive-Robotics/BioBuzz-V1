package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support;

import java.util.ArrayList;
import java.util.List;

/** Scaled QR fit with held-out prediction checks for u = kS*sign(v) + kV*v + kA*a. */
public final class DriveModelFit {
    private final List<double[]> training = new ArrayList<>(), validation = new ArrayList<>();
    private int count;

    public void add(double power, double sign, double velocity, double acceleration) {
        double[] row = {sign, velocity, acceleration, power};
        for (double v : row) if (!Double.isFinite(v)) return;
        (count++ % 5 == 4 ? validation : training).add(row);
    }

    public Result solve() {
        if (training.size() < 12 || validation.size() < 3) return Result.invalid("Not enough samples");
        int n = training.size();
        double[][] q = new double[3][n], r = new double[3][3];
        double[] scale = new double[3], qty = new double[3];
        for (int col = 0; col < 3; col++) {
            for (double[] row : training) scale[col] += row[col] * row[col];
            scale[col] = Math.sqrt(scale[col]);
            if (!Double.isFinite(scale[col]) || scale[col] < 1e-12) return Result.invalid("Invalid measurements or insufficient excitation");
            for (int i = 0; i < n; i++) q[col][i] = training.get(i)[col] / scale[col];
            // Reorthogonalization avoids the normal equations' squared condition number.
            for (int pass = 0; pass < 2; pass++) for (int prev = 0; prev < col; prev++) {
                double dot = 0;
                for (int i = 0; i < n; i++) dot += q[prev][i] * q[col][i];
                r[prev][col] += dot;
                for (int i = 0; i < n; i++) q[col][i] -= dot * q[prev][i];
            }
            for (double v : q[col]) r[col][col] += v * v;
            r[col][col] = Math.sqrt(r[col][col]);
            if (r[col][col] < 1e-4) return Result.invalid("Nearly dependent measurements; repeat with different powers");
            for (int i = 0; i < n; i++) {
                q[col][i] /= r[col][col];
                qty[col] += q[col][i] * training.get(i)[3];
            }
        }
        double[] k = new double[3];
        for (int i = 2; i >= 0; i--) {
            double rhs = qty[i];
            for (int j = i + 1; j < 3; j++) rhs -= r[i][j] * k[j];
            k[i] = rhs / r[i][i];
        }
        for (int i = 0; i < 3; i++) k[i] /= scale[i];
        for (double gain : k) if (!Double.isFinite(gain)) return Result.invalid("Nonfinite fitted coefficient");
        if (k[0] < 0 || k[1] <= 0 || k[2] <= 0) return Result.invalid("Nonphysical coefficients; repeat calibration");
        double squaredError = 0, squaredPower = 0;
        for (double[] row : validation) {
            double error = k[0] * row[0] + k[1] * row[1] + k[2] * row[2] - row[3];
            squaredError += error * error;
            squaredPower += row[3] * row[3];
        }
        double rmse = Math.sqrt(squaredError / validation.size());
        double relativeError = Math.sqrt(squaredError / Math.max(1e-12, squaredPower));
        return new Result(k, rmse, relativeError, relativeError <= .15,
                relativeError <= .15 ? "PASS held-out checks" : "Poor held-out prediction; do not copy");
    }

    public static final class Result {
        public final double[] gains;
        public final double rmse, relativeError;
        public final boolean valid;
        public final String status;
        private Result(double[] gains, double rmse, double relativeError, boolean valid, String status) {
            this.gains = gains; this.rmse = rmse; this.relativeError = relativeError;
            this.valid = valid; this.status = status;
        }
        private static Result invalid(String status) {
            return new Result(new double[3], Double.NaN, Double.NaN, false, status);
        }
    }
}
