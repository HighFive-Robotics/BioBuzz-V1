package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Testing.ChassisTests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning.LQRGainCalculator;
import org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.LqrLoopBenchmark;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.core.Util.utils.Constants;
import org.firstinspires.ftc.teamcode.core.Util.utils.Globals;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.*;

/** Moving drive-only baseline: same unpaced drive.update() used by autonomous, no simulated load. */
@Config
@Autonomous(name = "Benchmark LQR Auto Loop")
public class BenchmarkLQRAutoLoop extends LinearOpMode {
    public static double warmupSeconds = .5;
    public static double timeoutSeconds = 45;
    private final LqrLoopBenchmark benchmark = new LqrLoopBenchmark(20000);
    private double[] along, cross, heading;
    private boolean canApply;
    private String calibrationReason = "Not evaluated";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(1000);
        if (!Double.isFinite(warmupSeconds) || warmupSeconds < 0 || !Double.isFinite(timeoutSeconds)
                || timeoutSeconds <= warmupSeconds) throw new IllegalArgumentException("Invalid benchmark duration");
        final double warmup = warmupSeconds, timeout = timeoutSeconds;
        BezierSpline spline = TestLQRSpline.buildSpline();
        double initialHeading = TestLQRSpline.useFixedHeading ? Math.toRadians(TestLQRSpline.fixedHeadingDegrees)
                : Math.PI / 2 - spline.firstDerivative(0).getRelativeHeading();
        Pose startPose = new Pose(spline.calculate(0), initialHeading);
        SpeediDrive drive = new SpeediDrive(hardwareMap, startPose, telemetry, true);
        drive.measureUpdateCosts = true;
        telemetry.addLine("MOVING drive-only benchmark: follows the Test LQR Spline path once.");
        telemetry.addData("Place robot at", startPose);
        telemetry.addLine("Default: BIOBUZZ aisle loop, mechanisms inside the 40x40cm footprint.");
        telemetry.addLine("No 80Hz cap. B stops. Other subsystems are not part of this measurement.");
        telemetry.addData("Dashboard drawing enabled", Constants.useDashboard);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        String outcome = "STOPPED";
        long previousStart = 0, nextTelemetry = 0;
        double planningSeconds = 0;
        try {
            long planningStart = System.nanoTime();
            drive.setSpline_withLQR(spline);
            planningSeconds = (System.nanoTime() - planningStart) * 1e-9;
            long runStart = System.nanoTime();
            while (opModeIsActive() && !gamepad1.b) {
                long cycleStart = System.nanoTime();
                double elapsed = (cycleStart - runStart) * 1e-9;
                if (elapsed >= timeout) { outcome = "TIMEOUT"; break; }
                // Exactly the normal autonomous entry point, including real localization/motor I/O.
                drive.update();
                long driveEnd = System.nanoTime();
                if (previousStart != 0 && elapsed >= warmup && drive.lastFollowerSeconds > 0) {
                    benchmark.record((cycleStart - previousStart) * 1e-9, (driveEnd - cycleStart) * 1e-9,
                            drive.lastLocalizationSeconds, drive.lastFollowerSeconds, drive.lastDashboardSeconds,
                            drive.lqrFollower.getLastLoopSeconds());
                }
                previousStart = cycleStart;
                if (drive.robotIsStuck) { outcome = "STUCK"; break; }
                if (drive.lqrFollower.isFinished(drive.getCurrentPos(), drive.localizer.getVelocity())) {
                    outcome = "SUCCESS"; break;
                }
                if (cycleStart >= nextTelemetry) {
                    nextTelemetry = cycleStart + 1_000_000_000L;
                    telemetry.addData("Benchmark", "drive only, uncapped; B stops");
                    telemetry.addData("Samples", benchmark.count());
                    telemetry.addData("Progress", drive.getPercentageOfTrajectoryDone());
                    telemetry.update();
                }
            }
        } finally { drive.stop(); drive.measureUpdateCosts = false; }

        // Percentiles, Riccati solves and disk I/O are deliberately outside the moving loop.
        String report = report(outcome, planningSeconds, warmup);
        String file = save(report);
        telemetry.addLine(report);
        telemetry.addData("Report file", file);
        telemetry.update();
        boolean applied = false;
        while (opModeIsActive()) {
            if (gamepad1.x && canApply && !applied) {
                alongKPosition = along[0]; alongKVelocity = along[1];
                crossKPosition = cross[0]; crossKVelocity = cross[1];
                headingKPosition = heading[0]; headingKVelocity = heading[1];
                applied = true;
            }
            telemetry.addLine(report);
            telemetry.addData("Report file", file);
            telemetry.addLine(applied ? "Candidate gains applied for this app session; rerun Test LQR Spline to validate."
                    : canApply ? "X applies candidates in RAM only. Copy the saved values to Constants.java to keep them."
                    : "Candidates cannot be applied: " + calibrationReason);
            telemetry.update();
            sleep(100);
        }
    }

    private String report(String outcome, double planningSeconds, double warmup) {
        LqrLoopBenchmark.Summary period = benchmark.summarize(LqrLoopBenchmark.PERIOD);
        LqrLoopBenchmark.Summary controllerPeriod = benchmark.summarize(LqrLoopBenchmark.CONTROLLER_PERIOD);
        LqrLoopBenchmark.Summary drive = benchmark.summarize(LqrLoopBenchmark.DRIVE);
        StringBuilder result = new StringBuilder("LQR DRIVE-ONLY BENCHMARK\n");
        result.append("Outcome=").append(outcome).append("; samples=").append(benchmark.count())
                .append("; truncated=").append(benchmark.truncated()).append('\n');
        result.append("No future subsystem load included. Dashboard=").append(Constants.useDashboard)
                .append("; warmup excluded=").append(warmup).append("s\n");
        result.append(String.format(Locale.ROOT, "Planning (excluded): %.1fms; achieved mean %.1fHz\n", planningSeconds * 1000, 1 / period.mean));
        append(result, "Full loop interval", period);
        append(result, "Actual LQR interval", controllerPeriod);
        append(result, "Drive update including I/O", drive);
        append(result, "Localization", benchmark.summarize(LqrLoopBenchmark.LOCALIZATION));
        append(result, "Follower math", benchmark.summarize(LqrLoopBenchmark.FOLLOWER));
        append(result, "Dashboard", benchmark.summarize(LqrLoopBenchmark.DASHBOARD));
        for (double hz : new double[]{60, 80, 100}) result.append(String.format(Locale.ROOT,
                "%.0fHz budget minus drive p95: %.2fms (headroom estimate, not a subsystem guarantee)\n", hz, 1000 / hz - drive.p95 * 1000));
        result.append("Voltage used=").append(Globals.voltage).append("; last raw reading=").append(Globals.lastVoltageReading).append('\n');
        result.append("Model reference voltage=").append(modelReferenceVoltage).append("; profile budget=").append(profilePowerBudget).append('\n');
        result.append("Gains used during benchmark: along=").append(alongKPosition).append('/').append(alongKVelocity)
                .append(" cross=").append(crossKPosition).append('/').append(crossKVelocity)
                .append(" heading=").append(headingKPosition).append('/').append(headingKVelocity).append('\n');
        if (period.count == 0 || !Double.isFinite(period.median) || period.median <= 1e-6) {
            calibrationReason = "No usable timing data"; return result.toString();
        }
        double dt = controllerPeriod.median;
        along = LQRGainCalculator.solveK(forwardKV, forwardKA, LQRGainCalculator.qPositionAlong, LQRGainCalculator.qVelocityAlong, LQRGainCalculator.rEffortAlong, dt);
        cross = LQRGainCalculator.solveK(strafeKV, strafeKA, LQRGainCalculator.qPositionCross, LQRGainCalculator.qVelocityCross, LQRGainCalculator.rEffortCross, dt);
        heading = LQRGainCalculator.solveK(headingKV, headingKA, LQRGainCalculator.qPositionHeading, LQRGainCalculator.qVelocityHeading, LQRGainCalculator.rEffortHeading, dt);
        boolean observedStable = benchmark.stableAtObservedPeriods(forwardKV, forwardKA, along)
                && benchmark.stableAtObservedPeriods(strafeKV, strafeKA, cross)
                && benchmark.stableAtObservedPeriods(headingKV, headingKA, heading);
        canApply = outcome.equals("SUCCESS") && controllerPeriod.repeatable() && !benchmark.truncated() && observedStable;
        calibrationReason = canApply ? "Timing gate passed; physical tracking still needs validation"
                : "Requires successful run, >=200 samples/3s, repeatable timing, untruncated data and stable linear-model checks";
        result.append("Candidate design period (median seconds)=").append(dt).append('\n');
        result.append("Calibration gate: ").append(calibrationReason).append('\n');
        result.append("Stable at every observed interval in isolated linear model: ").append(observedStable).append('\n');
        if (canApply) LQRGainCalculator.loopTimeSeconds = dt;
        appendGains(result, "along", along); appendGains(result, "cross", cross); appendGains(result, "heading", heading);
        for (double hz : new double[]{60, 80, 100}) {
            boolean stable = LqrLoopBenchmark.stable(forwardKV, forwardKA, along[0], along[1], 1 / hz)
                    && LqrLoopBenchmark.stable(strafeKV, strafeKA, cross[0], cross[1], 1 / hz)
                    && LqrLoopBenchmark.stable(headingKV, headingKA, heading[0], heading[1], 1 / hz);
            result.append("Candidate linear-model stability at ").append(hz).append("Hz: ").append(stable).append('\n');
        }
        result.append("Model kV/kA: forward=").append(forwardKV).append('/').append(forwardKA)
                .append(" strafe=").append(strafeKV).append('/').append(strafeKA)
                .append(" heading=").append(headingKV).append('/').append(headingKA).append('\n');
        result.append("Qpos/Qvel/R: along=").append(LQRGainCalculator.qPositionAlong).append('/').append(LQRGainCalculator.qVelocityAlong).append('/').append(LQRGainCalculator.rEffortAlong)
                .append(" cross=").append(LQRGainCalculator.qPositionCross).append('/').append(LQRGainCalculator.qVelocityCross).append('/').append(LQRGainCalculator.rEffortCross)
                .append(" heading=").append(LQRGainCalculator.qPositionHeading).append('/').append(LQRGainCalculator.qVelocityHeading).append('/').append(LQRGainCalculator.rEffortHeading).append('\n');
        result.append("Linear stability excludes saturation, friction, localization delay and coupled mecanum dynamics.\n");
        return result.toString();
    }

    private static void append(StringBuilder text, String label, LqrLoopBenchmark.Summary s) {
        text.append(String.format(Locale.ROOT, "%s ms: mean %.3f median %.3f p95 %.3f p99 %.3f max %.3f\n",
                label, s.mean * 1000, s.median * 1000, s.p95 * 1000, s.p99 * 1000, s.maximum * 1000));
    }

    private static void appendGains(StringBuilder text, String axis, double[] gains) {
        text.append(axis).append("KPosition = ").append(gains[0]).append(";\n")
                .append(axis).append("KVelocity = ").append(gains[1]).append(";\n");
    }

    private String save(String text) {
        try {
            File root = hardwareMap.appContext.getExternalFilesDir(null);
            if (root == null) throw new IOException("External app storage unavailable");
            File directory = new File(root, "lqr-benchmarks");
            if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Cannot create report directory");
            File output = File.createTempFile("lqr-benchmark-", ".txt", directory);
            try (OutputStreamWriter writer = new OutputStreamWriter(new FileOutputStream(output), StandardCharsets.UTF_8)) { writer.write(text); }
            return output.getAbsolutePath();
        } catch (IOException e) { return "SAVE FAILED: " + e.getMessage(); }
    }
}
