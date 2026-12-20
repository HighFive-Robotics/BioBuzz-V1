package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Testing.ChassisTests;

import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.LqrLoopBenchmark;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.DriveModelFit;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.ControlLoopTiming;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning.LQRGainCalculator;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.LQRSplineFollower;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.LQRSplineFollower.PathMotionProfile;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.LQRSplineFollower.MecanumPowerAllocator;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.*;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

/** Step 7b: forward-axis model validation, with no along-track feedback or reference slowdown. */
@Config
@TeleOp(name = "Test LQR Straight Profile")
@Disabled
public class TestLQRStraightProfile extends LinearOpMode {
    // Audience-side aisle BELOW the hive in the field diagram, not through/under the structure.
    // Coordinates are robot centers. Verify clearance for the actual robot before START.
    public static double leftX = -120, rightX = 120, laneY = -120;
    public static double controlHz = 80;
    public static double correctionLimit = .08;
    public static double sweepLow = .45, sweepMiddle = .65, sweepHigh = .85;
    public static double rampSeconds = .4;
    public static double stopMarginCm = 15, reactionSeconds = .08;
    public static double abortCrossCm = 8, abortHeadingDegrees = 10;
    public static double runTimeoutSeconds = 10;

    private SpeediDrive drive;
    private final StraightModelValidation validation = new StraightModelValidation();
    private final ContinuousStallDetector stall = new ContinuousStallDetector();
    private final LqrLoopBenchmark measuredTiming = new LqrLoopBenchmark(16000);
    private StraightModelValidation.Result candidate;
    private final List<double[]> rows = new ArrayList<>();
    private PathMotionProfile profile;
    private ControlLoopTiming timing;
    private boolean running, braking, validPass;
    private int pass, direction;
    private double startX, length, y, elapsed, stopTime, peak, maxCross, maxHeading;
    private double lastV, lastPower, lastVoltage, windowTime, windowPower, windowV, windowSign, windowStartV;
    private double acceleration, steadyTime, steadySpeed, longestSteady;
    private double modelKS, modelKV, modelKA, referenceVoltage, budget, deceleration, requestedPower;
    private double sumDt, worstDt;
    private int intervals;
    private String outcome = "Ready", report = "";
    private double displayedProfileSpeed, displayedLead;

    @Override public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        if (!(rightX > leftX) || !Double.isFinite(leftX) || !Double.isFinite(rightX)
                || !Double.isFinite(laneY) || modelReferenceVoltage != 13
                || !(sweepLow > 0 && sweepLow < sweepMiddle && sweepMiddle < sweepHigh && sweepHigh <= .95)
                || !(rampSeconds >= .1) || !(correctionLimit >= 0 && correctionLimit <= .15)
                || !(runTimeoutSeconds > 0) || !(abortCrossCm > 0) || !(abortHeadingDegrees > 0))
            throw new IllegalArgumentException("Check lane, power levels, correction cap and 13V calibration");
        modelKS = forwardKS; modelKV = forwardKV; modelKA = forwardKA;
        referenceVoltage = modelReferenceVoltage; budget = profilePowerBudget;
        deceleration = Math.min(maxDeceleration, Constants.GoToPointConstants.forwardDeceleration);
        StraightModelValidation.brakingReserve(0, deceleration, reactionSeconds, stopMarginCm);
        length = rightX - leftX; y = laneY;
        drive = new SpeediDrive(hardwareMap, new Pose(leftX, y, DistanceUnit.CM, 90, AngleUnit.DEGREES), telemetry, true);
        drive.setRunMode(SpeediDrive.RunMode.MANUAL);
        telemetry.addLine("Clear audience-side lane. Robot faces +X (90 deg) for ALL passes, including reverse.");
        telemetry.addLine("START arms only. A runs one pass after placement. B aborts. X applies a validated candidate in RAM.");
        telemetry.addLine("Two profile passes, then three power levels in both directions; no automatic return motion.");
        telemetry.update();
        waitForStart();
        boolean wasA = false, wasX = false;
        long nextDisplay = 0;
        try {
            while (opModeIsActive()) {
                if (gamepad1.b) { if (running) finish("ABORTED by B", false); break; }
                if (!running && gamepad1.a && !wasA && pass < 8) startPass();
                wasA = gamepad1.a;
                if (!running && gamepad1.x && !wasX && candidate != null && candidate.valid) applyCandidate();
                wasX = gamepad1.x;
                if (running) tick();
                long now = System.nanoTime();
                if (now >= nextDisplay) { nextDisplay = now + 100_000_000L; display(); }
                if (running) {
                    timing.complete(System.nanoTime());
                    long wait = timing.remainingNanos(System.nanoTime());
                    if (wait > 0) Thread.sleep(wait / 1_000_000L, (int) (wait % 1_000_000L));
                } else sleep(20);
            }
        } finally {
            drive.stop();
            if (running) finish("STOPPED", false);
        }
    }

    private void startPass() {
        if (forwardKS != modelKS || forwardKV != modelKV || forwardKA != modelKA
                || modelReferenceVoltage != referenceVoltage || profilePowerBudget != budget) {
            outcome = "Model/budget changed; restart test to compare a consistent calibration"; return;
        }
        direction = pass % 2 == 0 ? 1 : -1;
        startX = direction > 0 ? leftX : rightX;
        // A explicitly acknowledges physical placement; there is never an automatic reset in motion.
        drive.resetPosition(new Pose(startX, y, DistanceUnit.CM, 90, AngleUnit.DEGREES));
        drive.motors.resetMinPowersToOvercomeFriction();
        Globals.setVoltage(hardwareMap.voltageSensor.iterator().next().getVoltage());
        if (!Globals.lastVoltageReadingValid) { outcome = "Invalid voltage: pass not started"; return; }
        Vector start = new Vector(startX, y), end = new Vector(startX + direction * length, y);
        BezierSpline line = BezierSpline.withFixedHeading(Math.PI / 2, end.subtract(start), end.subtract(start), start, end);
        profile = new PathMotionProfile(line, LQRSplineFollower.currentLimits(), 0, 0,
                profileSmoothingSeconds, maxProfileJerk);
        requestedPower = pass < 2 ? 0 : new double[]{sweepLow, sweepMiddle, sweepHigh}[(pass - 2) / 2];
        timing = new ControlLoopTiming(controlHz);
        elapsed = stopTime = peak = maxCross = maxHeading = windowTime = 0;
        lastV = lastPower = windowStartV = windowPower = windowV = windowSign = 0;
        steadyTime = steadySpeed = longestSteady = sumDt = worstDt = 0; intervals = 0;
        lastVoltage = Globals.voltage; rows.clear(); braking = false; validPass = true;
        drive.robotIsStuck = false;
        stall.reset();
        outcome = "RUNNING"; running = true;
        displayedProfileSpeed = displayedLead = 0;
    }

    private void tick() {
        if (isStopRequested()) { finish("STOPPED", false); return; }
        double dt = timing.begin(System.nanoTime()); elapsed += dt;
        drive.localizer.update();//One localization read; manual motor commands are sent below.
        Pose pose = drive.getCurrentPos();
        Vector velocity = drive.localizer.getVelocity();
        double v = velocity.rotate(pose.getHeading(AngleUnit.RADIANS)).getY();
        double travelled = direction * (pose.getX(DistanceUnit.CM) - startX);
        double cross = pose.getY(DistanceUnit.CM) - y;
        double headingError = Vector.wrapAngle(Math.PI / 2 - pose.getHeading(AngleUnit.RADIANS));
        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        Globals.setVoltage(voltage);
        if (!Double.isFinite(v) || !Double.isFinite(velocity.getX()) || !Double.isFinite(velocity.getY())
                || !Double.isFinite(velocity.getHeading()) || !Double.isFinite(travelled) || !Double.isFinite(cross) || !Double.isFinite(headingError)
                || !Globals.lastVoltageReadingValid || dt > .1) { finish("Invalid sensor or loop gap", false); return; }
        sumDt += dt; intervals++; worstDt = Math.max(worstDt, dt);
        measuredTiming.record(dt, 0, 0, 0, 0);
        if (dt > .05) validPass = false;
        if (!braking && pass >= 2 && lastPower != 0 && Math.abs(v) >= 8) collect(dt, v);
        else { windowTime = windowPower = windowV = windowSign = 0; windowStartV = v; }
        lastV = v;
        peak = Math.max(peak, direction * v);
        maxCross = Math.max(maxCross, Math.abs(cross)); maxHeading = Math.max(maxHeading, Math.abs(Math.toDegrees(headingError)));
        if (maxCross > abortCrossCm || maxHeading > abortHeadingDegrees || travelled < -5 || travelled >= length) {
            finish("Lane/endpoint bound exceeded", false); return;
        }
        if (elapsed >= runTimeoutSeconds) { finish("Timed out", false); return; }
        if (!braking && stall.update(elapsed, true, velocity.getMagnitude(), velocity.getHeading(),
                Constants.GoToPointConstants.velocityThreshold, Math.toRadians(angularVelocityTolerance),
                Constants.GoToPointConstants.stuckTimeoutSeconds)) { finish("STUCK", false); return; }
        PathMotionProfile.State planned = profile.get(elapsed);
        double reserve = StraightModelValidation.brakingReserve(Math.max(0, direction * v), deceleration, reactionSeconds, stopMarginCm);
        if (!braking && (length - travelled <= reserve || planned.done && pass < 2)) {
            braking = true; steadyTime = 0;
        }
        Vector command = new Vector(0, 0, 0);
        if (!braking) {
            double forward = pass < 2
                    ? direction * (modelKS * Range.clip(planned.velocity / Math.max(frictionVelocityDeadband, 1e-6), 0, 1)
                        + modelKV * planned.velocity + modelKA * planned.acceleration) * referenceVoltage / voltage
                    : direction * requestedPower * Math.min(1, elapsed / rampSeconds);
            forward = Range.clip(forward, -1, 1);
            // Only small lateral/heading trim. No along-position or along-velocity feedback.
            double strafe = Range.clip(crossKPosition * cross + crossKVelocity * velocity.getY(), -correctionLimit, correctionLimit);
            double turn = Range.clip(headingKPosition * headingError - headingKVelocity * velocity.getHeading(), -correctionLimit, correctionLimit);
            command = MecanumPowerAllocator.allocate(new Vector(strafe, 0, turn), new Vector(0, forward, 0), 1, 0).power;
        } else {
            stopTime = Math.abs(v) <= Constants.GoToPointConstants.velocityThreshold
                    && Math.abs(velocity.getHeading()) <= Math.toRadians(angularVelocityTolerance) ? stopTime + dt : 0;
        }
        drive.motors.setMotorPowerForced(command);
        drive.motors.update();
        lastPower = command.getY(); lastVoltage = voltage;
        displayedProfileSpeed = planned.velocity;
        displayedLead = travelled - planned.position;
        if (stopTime >= .25) finish("COMPLETED", validPass);
    }

    private void collect(double dt, double v) {
        if (windowTime == 0) windowStartV = lastV;
        windowTime += dt;
        windowPower += DrivePhysics.normalizedPower(lastPower, lastVoltage, referenceVoltage) * dt;
        windowV += .5 * (lastV + v) * dt;
        windowSign += Math.signum(v) * dt;
        if (windowTime < .1) return;
        acceleration = (v - windowStartV) / windowTime;
        rows.add(new double[]{windowPower / windowTime, windowSign / windowTime, windowV / windowTime, acceleration});
        if (Math.abs(acceleration) < 15 && elapsed > rampSeconds + .2) {
            steadyTime += windowTime;
            if (steadyTime >= .3) { steadySpeed = Math.abs(v); longestSteady = Math.max(longestSteady, steadyTime); }
        } else steadyTime = 0;
        windowTime = windowPower = windowV = windowSign = 0;
    }

    private void finish(String reason, boolean accept) {
        drive.stop(); running = false; outcome = reason;
        drive.robotIsStuck = reason.equals("STUCK");
        if (pass >= 2 && reason.equals("COMPLETED") && rows.size() < 5) { accept = false; outcome = "Repeat pass: fewer than five model windows"; }
        if (pass >= 2 && reason.equals("COMPLETED") && (maxCross > 3 || maxHeading > 3)) {
            accept = false; outcome = "Repeat pass: fitting requires cross <=3 cm and heading <=3 degrees";
        }
        if (!accept && reason.equals("COMPLETED") && outcome.equals(reason)) outcome = "REJECTED: repeat pass (tracking or timing quality)";
        if (pass >= 2 && accept) validation.accept((pass - 2) / 2, direction, rows);
        report = String.format(java.util.Locale.ROOT, "Peak %.1f cm/s; plan %.1f; cross peak %.2f cm; %s",
                peak, profile.getPeakVelocity(), maxCross, longestSteady >= .3
                        ? String.format(java.util.Locale.ROOT, "steady %.1f cm/s at this duty", steadySpeed)
                        : "top speed NOT established (no steady plateau)");
        candidate = validation.solve(modelKS, modelKV, modelKA);
        // Rejected sweeps stay on the same pass so the user can reposition and retry.
        if (accept || pass < 2 && reason.equals("COMPLETED")) pass++;
    }

    private void applyCandidate() {
        if (modelReferenceVoltage != referenceVoltage || forwardKS != modelKS || forwardKV != modelKV || forwardKA != modelKA) {
            outcome = "Constants changed; restart validation before applying"; return;
        }
        LqrLoopBenchmark.Summary periods = measuredTiming.summarize(LqrLoopBenchmark.PERIOD);
        if (measuredTiming.truncated() || !periods.repeatable()) { outcome = "Timing too irregular to apply gains"; return; }
        double dt = periods.median;
        double[] gains = LQRGainCalculator.solveK(candidate.gains[1], candidate.gains[2],
                LQRGainCalculator.qPositionAlong, LQRGainCalculator.qVelocityAlong, LQRGainCalculator.rEffortAlong, dt);
        if (!measuredTiming.stableAtObservedPeriods(candidate.gains[1], candidate.gains[2], gains)
                || !Double.isFinite(gains[0]) || !Double.isFinite(gains[1])) { outcome = "Invalid gain calculator settings"; return; }
        forwardKS = candidate.gains[0]; forwardKV = candidate.gains[1]; forwardKA = candidate.gains[2];
        alongKPosition = gains[0]; alongKVelocity = gains[1];
        LQRGainCalculator.loopTimeSeconds = dt;
        outcome = "Applied forward model + along gains in RAM. Copy all five; repeat profile test, then Test LQR Spline.";
    }

    private void display() {
        telemetry.addData("1 status", outcome);
        telemetry.addData("2 pass", "%d/8: %s", Math.min(8, pass + 1), pass < 2 ? "profile only" : "power sweep");
        telemetry.addData("3 placement for next A", "X %.1f / Y %.1f, heading 90 deg", pass % 2 == 0 ? leftX : rightX, y);
        telemetry.addData("4 result", report);
        if (running) {
            telemetry.addData("5 profile / actual speed", "%.1f / %.1f cm/s", displayedProfileSpeed, direction * lastV);
            telemetry.addData("6 robot lead over profile", displayedLead);
        }
        telemetry.addData("7 timing mean / worst", "%.1f Hz / %.1f ms", intervals / Math.max(sumDt, 1e-9), worstDt * 1000);
        if (candidate != null) {
            telemetry.addData("8 fit", candidate.status);
            telemetry.addData("8a held-out error old / new", "%.1f%% / %.1f%%", candidate.oldError * 100, candidate.newError * 100);
            if (candidate.valid) telemetry.addData("8b candidate KS / KV / KA", "%.9f / %.9f / %.9f", candidate.gains[0], candidate.gains[1], candidate.gains[2]);
        }
        telemetry.addData("8c current along gains (copy after X)", "%.9f / %.9f", alongKPosition, alongKVelocity);
        telemetry.addLine("A: placed and ready. B: stop. X: apply valid candidate while stopped. Keep Dashboard settings fixed during this session.");
        telemetry.update();
    }

    // Test-specific calculations stay with the opmode that owns them.
    /** Fits complete, accepted straight passes; validates against independent opposite-direction passes. */
    public static final class StraightModelValidation {
        private final List<double[]> train = new ArrayList<>(), check = new ArrayList<>();
        private final boolean[][] accepted = new boolean[3][2];

        /** Rows contain normalized power, sign(velocity), velocity, acceleration. */
        public void accept(int level, int direction, List<double[]> rows) {
            if (level < 0 || level >= 3 || rows.size() < 5) return;
            int side = direction > 0 ? 0 : 1;
            if (accepted[level][side]) return;
            for (double[] row : rows) {
                if (row.length != 4) return;
                for (double value : row) if (!Double.isFinite(value)) return;
            }
            for (double[] row : rows) (side == 0 ? train : check).add(row.clone());
            accepted[level][side] = true;
        }

        public Result solve(double ks, double kv, double ka) {
            for (boolean[] level : accepted) for (boolean side : level)
                if (!side) return new Result(false, "Complete all three powers in both directions", null, Double.NaN, Double.NaN);
            DriveModelFit fitter = new DriveModelFit();
            for (double[] row : train) fitter.add(row[0], row[1], row[2], row[3]);
            DriveModelFit.Result fit = fitter.solve();
            if (!fit.valid) return new Result(false, fit.status, null, Double.NaN, Double.NaN);
            double oldError = relativeError(check, new double[]{ks, kv, ka});
            double newError = relativeError(check, fit.gains);
            // Improvement must survive entire held-out passes, not merely neighboring time samples.
            boolean valid = newError <= .15 && newError < oldError * .9;
            return new Result(valid, valid ? "PASS independent reverse passes; candidate available"
                    : "Keep current model: candidate does not improve independent passes enough",
                    fit.gains, oldError, newError);
        }

        private static double relativeError(List<double[]> rows, double[] k) {
            double error = 0, power = 0;
            for (double[] row : rows) {
                double delta = k[0] * row[1] + k[1] * row[2] + k[2] * row[3] - row[0];
                error += delta * delta;
                power += row[0] * row[0];
            }
            return Math.sqrt(error / Math.max(1e-12, power));
        }

        public static double brakingReserve(double speed, double deceleration, double latency, double margin) {
            if (!Double.isFinite(speed) || !Double.isFinite(deceleration) || deceleration <= 0
                    || !Double.isFinite(latency) || latency < 0 || !Double.isFinite(margin) || margin < 0)
                throw new IllegalArgumentException("Invalid stopping limits");
            speed = Math.max(0, speed);
            return speed * speed / (2 * deceleration) + speed * latency + margin;
        }

        public static final class Result {
            public final boolean valid;
            public final String status;
            public final double[] gains;
            public final double oldError, newError;
            private Result(boolean valid, String status, double[] gains, double oldError, double newError) {
                this.valid = valid; this.status = status; this.gains = gains;
                this.oldError = oldError; this.newError = newError;
            }
        }
    }
}
