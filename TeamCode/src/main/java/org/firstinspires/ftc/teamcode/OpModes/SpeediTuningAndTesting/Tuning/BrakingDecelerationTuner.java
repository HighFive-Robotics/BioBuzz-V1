package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.GoToPointConstants.velocityThreshold;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.ControlLoopTiming;

/**
 * Measures the braking deceleration used by the physical braking glide predictor
 * (GoToPointConstants.forwardDeceleration / lateralDeceleration, or
 * LQRSplineConstants.headingBrakingDeceleration).
 * <p>
 * It accelerates, cuts power and measures the glide with the SAME formula the predictor uses
 * (deceleration = (startSpeed^2 - endSpeed^2) / (2 * glide distance)).
 * Runs alternate direction; allow space for powered motion plus braking. Repeats are averaged.
 * <p>
 * axis 0 = forward, 1 = strafe, 2 = heading (radians). Repeat at several powers to check whether
 * constant deceleration is a good approximation. Verify translation with "Test Predicted Pose".
 */
@Config
@Disabled
@TeleOp(name = "Braking Deceleration Tuner")
public class BrakingDecelerationTuner extends LinearOpMode {
    public static int axis = 0;//0 forward, 1 strafe, 2 heading
    public static double power = 0.7;
    public static double runSeconds = 1.0;
    public static double minAngularVelocityForMeasurement = 0.5;
    public static double angularStopThreshold = 0.05;
    public static double maxRunDistance = 100;//cm, the run ends early if the robot travels this far
    public static double settleSeconds = 0.5;
    public static int repeats = 4;
    public static double controlHz = 80;//60–100, sampled at opmode start
    public static double minVelocityForMeasurement = 40;//cm/s, a braking sample only counts above this speed
    private final BrakingStatistics statistics = new BrakingStatistics();

    private SpeediDrive drive;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    private int phase = 0;//0 settle, 1 run, 2 brake, 3 done
    private int direction = 1;
    private int runsDone = 0;
    private double lastMeasuredDeceleration = 0;
    private double brakeStartVelocity = 0;
    private Pose runStartPose = new Pose();
    private Pose brakeStartPose = new Pose();
    private double previousHeading, angularGlide;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        ControlLoopTiming loopTiming = new ControlLoopTiming(controlHz);
        long nextTelemetry = 0;
//the drivetrain brakes at zero power, so the glide is measured with it braking too
        drive = new SpeediDrive(hardwareMap, new Pose(), telemetry, true, true);
        drive.setRunMode(SpeediDrive.RunMode.MANUAL);

        telemetry.addLine("axis 0 = forward, 1 = strafe, 2 = heading");
        telemetry.addLine("Place the robot in the middle of a clear lane (~1.5m each way)");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        phaseTimer.reset();

        try {
        while (opModeIsActive()) {
            drive.update(loopTiming.begin(System.nanoTime()));
            switch (phase) {
                case 0://settle
                    applyPower(0);
                    if (phaseTimer.seconds() >= settleSeconds) {
                        runStartPose = drive.getCurrentPos();
                        phase = 1;
                        phaseTimer.reset();
                    }
                    break;
                case 1://accelerate
                    applyPower(power * direction);
                    if (phaseTimer.seconds() >= runSeconds || (axis != 2 && distanceFrom(runStartPose) >= maxRunDistance)) {
                        brakeStartVelocity = Math.abs(axisVelocity());
                        brakeStartPose = drive.getCurrentPos();
                        previousHeading = brakeStartPose.getHeading(AngleUnit.RADIANS);
                        angularGlide = 0;
                        applyPower(0);
                        phase = 2;
                        phaseTimer.reset();
                    }
                    break;
                case 2://braking, wait for full stop and measure the glide
                    applyPower(0);
                    double nowHeading = drive.getCurrentPos().getHeading(AngleUnit.RADIANS);
                    angularGlide += Vector.wrapAngle(nowHeading - previousHeading);
                    previousHeading = nowHeading;
                    double endSpeed = Math.abs(axisVelocity());
                    if (endSpeed <= (axis == 2 ? angularStopThreshold : velocityThreshold)) {
                        double glide = axis == 2 ? Math.abs(angularGlide) : distanceFrom(brakeStartPose);
                        if (glide >= (axis == 2 ? .01 : 1) && brakeStartVelocity >=
                                (axis == 2 ? minAngularVelocityForMeasurement : minVelocityForMeasurement)) {
                            // Account for the nonzero terminal measurement threshold.
                            lastMeasuredDeceleration = (brakeStartVelocity * brakeStartVelocity - endSpeed * endSpeed) / (2.0 * glide);
                            statistics.add(lastMeasuredDeceleration, direction);
                        } else {
                            statistics.add(Double.NaN, direction);
                        }
                        runsDone++;
                        direction = -direction;
                        phase = runsDone >= repeats ? 3 : 0;
                        phaseTimer.reset();
                    }
                    break;
                case 3://done
                    applyPower(0);
                    break;
            }
            long now = System.nanoTime();
            if (now >= nextTelemetry) {
                nextTelemetry = now + 100_000_000L;
                telemetry.addData("Achieved control Hz", loopTiming.achievedHz());
                telemetry.addData("Skipped ticks", loopTiming.skippedTicks());
                sendTelemetry();
            }
            loopTiming.complete(System.nanoTime());
            long wait = loopTiming.remainingNanos(System.nanoTime());
            if (wait > 0) Thread.sleep(wait / 1_000_000L, (int) (wait % 1_000_000L));
        }
        } finally { drive.stop(); }
    }

    private void applyPower(double value) {
        if (axis == 2) drive.motors.setMotorPowerForced(new Vector(0, 0, value));
        else if (axis == 1) drive.motors.setMotorPowerForced(new Vector(value, 0, 0));
        else drive.motors.setMotorPowerForced(new Vector(0, value, 0));
    }

    private double axisVelocity() {
        if (axis == 2) return drive.localizer.getVelocity().getHeading();
        Vector robotVelocity = drive.localizer.getVelocity().rotate(drive.getCurrentPos().getHeading(AngleUnit.RADIANS));
        return axis == 1 ? robotVelocity.getX() : robotVelocity.getY();
    }

    private double distanceFrom(Pose reference) {
        return drive.getCurrentPos().distanceTo(reference, DistanceUnit.CM);
    }

    private void sendTelemetry() {
        telemetry.addData("Axis", axis == 2 ? "heading (headingBrakingDeceleration, rad/s^2)" : axis == 1 ? "strafe (lateralDeceleration)" : "forward (forwardDeceleration)");
        telemetry.addData("Phase", phase == 3 ? "DONE" : (phase == 2 ? "braking" : (phase == 1 ? "running" : "settling")));
        telemetry.addData("Runs done", runsDone + "/" + repeats);
        telemetry.addData("Velocity at brake", brakeStartVelocity);
        telemetry.addData("Last measured deceleration", lastMeasuredDeceleration);
        telemetry.addData("Candidate mean deceleration", statistics.mean());
        telemetry.addData("Calibration quality", statistics.status());
        telemetry.addData("Valid / rejected runs", "%d / %d", statistics.count(), statistics.rejected());
        telemetry.addData("Min / max deceleration", "%.3f / %.3f", statistics.minimum(), statistics.maximum());
        telemetry.addData("Positive / negative direction means", "%.3f / %.3f", statistics.positiveMean(), statistics.negativeMean());
        telemetry.addData("Repeatability spread (percent)", 100 * statistics.variation());
        telemetry.addData("Direction difference (percent)", 100 * statistics.directionDifference());
        telemetry.addLine(phase == 3 ? "Only accept repeatable results, then verify at other speeds. Translation: GoToPointConstants; heading: LQRSplineConstants.headingBrakingDeceleration." : "");
        telemetry.update();
    }

    // Test-specific calculations stay with the opmode that owns them.
    /** Repeatability checks for a constant-deceleration braking model; never changes robot constants. */
    public static final class BrakingStatistics {
        private int count, positiveCount, negativeCount, rejected;
        private double mean, m2, positiveSum, negativeSum;
        private double minimum = Double.POSITIVE_INFINITY, maximum;

        public void add(double deceleration, int direction) {
            if (!Double.isFinite(deceleration) || deceleration <= 0 || direction == 0) { rejected++; return; }
            count++;
            double difference = deceleration - mean;
            mean += difference / count;
            m2 += difference * (deceleration - mean);
            minimum = Math.min(minimum, deceleration);
            maximum = Math.max(maximum, deceleration);
            if (direction > 0) { positiveCount++; positiveSum += deceleration; }
            else { negativeCount++; negativeSum += deceleration; }
        }

        public int count() { return count; }
        public int rejected() { return rejected; }
        public double mean() { return mean; }
        public double minimum() { return count == 0 ? Double.NaN : minimum; }
        public double maximum() { return count == 0 ? Double.NaN : maximum; }
        public double positiveMean() { return positiveCount == 0 ? Double.NaN : positiveSum / positiveCount; }
        public double negativeMean() { return negativeCount == 0 ? Double.NaN : negativeSum / negativeCount; }
        public double variation() { return count < 2 ? Double.NaN : Math.sqrt(m2 / (count - 1)) / mean; }
        public double directionDifference() { return Math.abs(positiveMean() - negativeMean()) / mean; }
        public String status() {
            if (positiveCount < 2 || negativeCount < 2) return "MORE DATA: need two valid runs per direction";
            if (variation() > .15) return "INCONSISTENT: spread exceeds 15%";
            if (directionDifference() > .20) return "ASYMMETRIC: direction means differ by more than 20%";
            return "REPEATABLE: verify at other speeds before copying";
        }
    }
}
