package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.hPIDCoeff_LQR;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.headingTolerance;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.pidHandoverFraction;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.positionTolerance;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.terminalBreakawayPower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LQRSplineConstants.xyPIDCoeff_LQR;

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
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.CubicBezierCurve;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

/**
 * Tunes the PID that closes the END of an LQR spline, the part the feedforward cannot reach.
 * <p>
 * The robot drives a short straight path back and forth, flipping its target heading every run, and
 * reports the only number that matters for an autonomous: <b>lost seconds</b>, the time between
 * arriving at the end of the path and actually being finished. Everything is live on the dashboard,
 * so a run is never wasted: change a value, watch the next stop.
 * <p>
 * Place the robot with {@code distanceInCM} of clear space in FRONT of it (the first run goes
 * forward, the next comes back, so that is all the room it ever needs).
 * <p>
 * <b>Tuning order</b>
 * <ol>
 * <li><b>terminalBreakawayPower</b> - raise it until the robot always makes its last move instead of
 * stopping short. If it jitters on the spot, lower it. Do this first: no PID gain helps while the
 * wheels cannot break loose at all.</li>
 * <li><b>p</b> of {@code xyPIDCoeff_LQR}, then of {@code hPIDCoeff_LQR} - raise until "lost" stops
 * improving. Too high shows up as direction changes above 1.</li>
 * <li><b>d</b> - only if direction changes stay above 1. It damps the last approach.</li>
 * <li><b>i</b> - only if the final error is consistently biased the same way (always short, always
 * left). Keep it tiny; it is the term that makes robots crawl.</li>
 * </ol>
 * <b>Overshoot is not a PID problem.</b> If the robot sails past the endpoint before coming back, the
 * profile planned a stop the robot cannot physically make: lower {@code maxDeceleration} towards the
 * {@code forwardDeceleration} you measured with the Braking Deceleration Tuner. Braking gently enough
 * to actually stop on target is FASTER than braking hard and having to come back.
 */
@Config
@Disabled
@TeleOp(name = "LQR Endgame PID Tuner")
public class LQREndgamePIDTuner extends LinearOpMode {
    public static double distanceInCM = 100;
    //the target heading flips by this much every run, so the endgame has to close a heading error too
    public static double headingChangeInDegrees = 45;
    public static boolean strafeInsteadOfForward = false;
    public static double pauseSecondsBetweenRuns = 0.6;
    //a run that cannot finish is counted as failed after this long, so the tuner never hangs
    public static double giveUpSecondsAfterPlanned = 4;

    private SpeediDrive drive;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime pauseTimer = new ElapsedTime();

    private boolean pausing = false;
    private int direction = 1;
    private Pose homePose = new Pose();
    private Vector awayPoint = new Vector(0, 0);
    private Vector laneVector = new Vector(0, 1);
    private Vector runTarget = new Vector(0, 0);
    private Vector runHeadingVector = new Vector(0, 1);

    private boolean reachedEnd;
    private double endReachedAt;
    private double overshoot;
    private int directionChanges;
    private double lastAlongVelocity;

    private double lastLost, lastOvershoot, lastPositionError, lastHeadingError;
    private int lastDirectionChanges;
    private double sumLost, sumOvershoot, sumPositionError, sumHeadingError;
    private int runs, failed;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        drive = new SpeediDrive(hardwareMap, new Pose(0, 0, DistanceUnit.CM, 0, AngleUnit.RADIANS), telemetry, true);

        telemetry.addLine("Leave " + distanceInCM + "cm of clear space in FRONT of the robot.");
        telemetry.addLine("A resets the statistics, B stops.");
        telemetry.update();
        waitForStart();

        drive.update();
        captureLane();
        startRun();
        boolean wasA = false;

        while (opModeIsActive()) {
            if (gamepad1.a && !wasA) resetStatistics();
            wasA = gamepad1.a;
            if (gamepad1.b) break;

            drive.update();

            if (pausing) {
                if (pauseTimer.seconds() >= pauseSecondsBetweenRuns) startRun();
            } else {
                trackRun();
                if (drive.isDone()) finishRun(false);
                else if (runTimer.seconds() > plannedDuration() + giveUpSecondsAfterPlanned) finishRun(true);
            }

            report();
        }

        drive.setRunMode(SpeediDrive.RunMode.MANUAL);
        drive.stop();
    }

    /**
     * Both ends of the shuttle are fixed once, at INIT. Rebuilding them from wherever the robot
     * happens to be would let a run that ended crooked aim the next one somewhere new, and the test
     * would slowly walk itself across the field instead of staying in its lane.
     */
    private void captureLane() {
        homePose = drive.getCurrentPos();
        Vector step = strafeInsteadOfForward
                ? new Vector(distanceInCM, 0)
                : new Vector(0, distanceInCM);
        //the lane is given in the ROBOT frame, so a robot that starts crooked still drives straight ahead
        laneVector = step.rotate(-homePose.getHeading(AngleUnit.RADIANS));
        awayPoint = homePose.toVec().add(laneVector);
    }

    private void startRun() {
        boolean goingAway = direction > 0;
        Vector from = goingAway ? homePose.toVec() : awayPoint;
        runTarget = goingAway ? awayPoint : homePose.toVec();
        runHeadingVector = goingAway ? laneVector : laneVector.scalarMultiply(-1);

        //a straight Bezier: the control points sit on the line, so the path is a line
        double targetHeading = homePose.getHeading(AngleUnit.RADIANS)
                + Math.toRadians(goingAway ? 0 : headingChangeInDegrees);
        BezierSpline path = BezierSpline.withFixedHeading(targetHeading, new CubicBezierCurve(
                from,
                from.add(runHeadingVector.scalarMultiply(1.0 / 3.0)),
                from.add(runHeadingVector.scalarMultiply(2.0 / 3.0)),
                runTarget));

        drive.setSpline_withLQR(path);
        // This tuner deliberately exercises the legacy endgame. The default auto endpoint now
        // reuses GoToPoint and is tuned through ChassisPIDTuner instead.
        drive.lqrFollower.useExternalEndgame(false);
        direction = -direction;

        reachedEnd = false;
        endReachedAt = 0;
        overshoot = 0;
        directionChanges = 0;
        lastAlongVelocity = 0;
        pausing = false;
        runTimer.reset();
    }

    private void trackRun() {
        if (drive.lqrFollower == null) return;
        if (!reachedEnd && drive.lqrFollower.getSettling() > 0) {
            reachedEnd = true;
            endReachedAt = runTimer.seconds();
        }
        if (!reachedEnd) return;

        //how far past the endpoint the robot got, measured along the direction it was travelling
        Vector unit = runHeadingVector.scalarMultiply(1.0 / Math.max(runHeadingVector.getMagnitude(), 1e-6));
        overshoot = Math.max(overshoot, Vector.dot(drive.getCurrentPos().toVec().subtract(runTarget), unit));

        //every reversal after arriving is one visible wiggle
        double alongVelocity = Vector.dot(drive.localizer.getVelocity(), unit);
        if (alongVelocity * lastAlongVelocity < 0 && Math.abs(alongVelocity) > 2) directionChanges++;
        lastAlongVelocity = alongVelocity;
    }

    private void finishRun(boolean gaveUp) {
        lastLost = reachedEnd ? runTimer.seconds() - endReachedAt : runTimer.seconds();
        lastOvershoot = overshoot;
        lastDirectionChanges = directionChanges;
        lastPositionError = drive.getCurrentPos().toVec().subtract(runTarget).getMagnitude();
        lastHeadingError = drive.lqrFollower == null ? 0 : Math.abs(drive.lqrFollower.getHeadingErrorInDegrees());

        runs++;
        if (gaveUp) failed++;
        sumLost += lastLost;
        sumOvershoot += lastOvershoot;
        sumPositionError += lastPositionError;
        sumHeadingError += lastHeadingError;

        drive.setRunMode(SpeediDrive.RunMode.MANUAL);
        drive.stop();
        pausing = true;
        pauseTimer.reset();
    }

    private double plannedDuration() {
        return drive.lqrFollower == null ? 0 : drive.lqrFollower.getPlannedDuration();
    }

    private void resetStatistics() {
        runs = 0;
        failed = 0;
        sumLost = sumOvershoot = sumPositionError = sumHeadingError = 0;
    }

    private void report() {
        telemetry.addLine("--- LAST STOP ---");
        telemetry.addData("lost at the end", "%.2f s", lastLost);
        telemetry.addData("overshoot", "%.1f cm", lastOvershoot);
        telemetry.addData("final error", "%.1f cm / %.1f deg", lastPositionError, lastHeadingError);
        telemetry.addData("direction changes", lastDirectionChanges);

        if (runs > 0) {
            telemetry.addLine("--- AVERAGE OF " + runs + " STOPS ---");
            telemetry.addData("lost at the end", "%.2f s", sumLost / runs);
            telemetry.addData("overshoot", "%.1f cm", sumOvershoot / runs);
            telemetry.addData("final error", "%.1f cm / %.1f deg", sumPositionError / runs, sumHeadingError / runs);
            telemetry.addData("never finished", failed);
        }

        telemetry.addLine("--- WHAT TO CHANGE ---");
        telemetry.addLine(advice());
        telemetry.addLine("--- LIVE VALUES ---");
        telemetry.addData("xyPIDCoeff_LQR", "p %.4f  i %.4f  d %.4f", xyPIDCoeff_LQR.p, xyPIDCoeff_LQR.i, xyPIDCoeff_LQR.d);
        telemetry.addData("hPIDCoeff_LQR", "p %.3f  i %.3f  d %.3f", hPIDCoeff_LQR.p, hPIDCoeff_LQR.i, hPIDCoeff_LQR.d);
        telemetry.addData("terminalBreakawayPower", terminalBreakawayPower);
        telemetry.addData("pidHandoverFraction", pidHandoverFraction);
        //at the edge of the tolerance the P term alone should be worth about the breakaway power
        telemetry.addData("suggested starting p", "xy %.4f   h %.2f",
                terminalBreakawayPower / Math.max(positionTolerance, 1e-6),
                terminalBreakawayPower / Math.max(Math.toRadians(headingTolerance), 1e-6));
        telemetry.addData("state", pausing ? "pausing" : (reachedEnd ? "settling" : "driving"));
        telemetry.update();
    }

    private String advice() {
        if (failed > 0 && failed >= runs) return "It never finishes: raise terminalBreakawayPower, then p.";
        if (lastOvershoot > 2 * positionTolerance)
            return "Sails past the endpoint: that is the profile, not the PID.\nLower maxDeceleration towards your measured forwardDeceleration.";
        if (lastDirectionChanges > 1) return "It is hunting: lower p, or raise d a little.";
        if (lastPositionError > positionTolerance || lastHeadingError > headingTolerance)
            return "Stops short: raise p (xy for distance, h for heading).\nIf it is short the same way every run, add a very small i.";
        if (lastLost > 0.25) return "Closing, but slowly: raise p.";
        return "Good. Copy these values into Constants.LQRSplineConstants.";
    }
}
