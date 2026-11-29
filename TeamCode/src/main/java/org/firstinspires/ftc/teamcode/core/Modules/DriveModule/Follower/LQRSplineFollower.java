package org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Follower;

import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.alongKPosition;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.alongKVelocity;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.alongLagTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.angularVelocityTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.endgamePositionTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.endgameHeadingTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.forwardDeceleration;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.lateralDeceleration;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossKPosition;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossKVelocity;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossIntegralGain;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossIntegralPowerLimit;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossTrackSlowdownEnd;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.crossTrackSlowdownStart;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.forwardKA;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.forwardKS;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.forwardKV;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.frictionOmegaDeadband;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.frictionVelocityDeadband;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.hPIDCoeff_LQR;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingKA;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingKPosition;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingKS;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingKVelocity;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingKV;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingIntegralGain;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingIntegralPowerLimit;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingPidAuthorityOnPath;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingSlowdownEnd;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingSlowdownStart;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxAcceleration;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxCorrectionPower;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxDeceleration;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxHeadingPower;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxLateralAcceleration;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.minPathSpeedScale;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pathIntegralLeak;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pathScaleDropRate;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pathScaleRiseRate;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pidHandoverFraction;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.positionTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.profilePowerBudget;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.profileSamples;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.strafeKA;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.strafeKS;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.strafeKV;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.terminalBreakawayPower;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.velocityTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.planCorrectionReserve;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.xyPIDCoeff_LQR;

import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.modelReferenceVoltage;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.headingBrakingDeceleration;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.DrivePhysics;
import org.firstinspires.ftc.teamcode.core.Util.utils.Globals;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pathRateResponseSeconds;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.frictionResponseSeconds;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.profileSmoothingSeconds;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.maxProfileJerk;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.pidHandoverDistance;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SplineGenerator.Spline;
import org.firstinspires.ftc.teamcode.core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.core.Util.Math.Vector;

import java.util.Arrays;
import java.util.TreeSet;

public class LQRSplineFollower {
    private boolean externalEndgame;

    /** SpeediDrive owns the shared GoToPoint controller; standalone followers retain the legacy endgame. */
    public void useExternalEndgame(boolean enabled) { externalEndgame = enabled; }
    public boolean readyForExternalEndgame() { return externalEndgame && endVelocity <= 0 && profileDone; }
    public void recordExternalEndgameCommand(Vector power) {
        lastWheelDemand = MecanumPowerAllocator.wheelDemand(power);
        // GoToPoint uses the chassis friction/normalization wrapper, not the LQR allocator.
        lastFeedforwardScale = lastCorrectionScale = Double.NaN;
        lastFriction = new Vector(0, 0, 0);
        crossIntegralPower = headingIntegralPower = 0;
    }
    private final Spline trajectory;
    private final PathMotionProfile profile;
    private final ProfileClock profileClock;
    private final LocalPathProjection projection;
    private final double[] projectionStops;
    private double closestS;
    private double elapsedSeconds, lastDesiredVelocity, lastActualAlongVelocity;
    private final double headingDerivativeStep;
    private final double endVelocity;
    private final ElapsedTime timer = new ElapsedTime();
    private final Telemetry telemetry;
    //small trim on top of the LQR for residual errors, mostly through the kI term
    private final PIDController xPid = new PIDController(xyPIDCoeff_LQR.p, xyPIDCoeff_LQR.i, xyPIDCoeff_LQR.d);
    private final PIDController yPid = new PIDController(xyPIDCoeff_LQR.p, xyPIDCoeff_LQR.i, xyPIDCoeff_LQR.d);
    private final PIDController hPid = new PIDController(hPIDCoeff_LQR.p, hPIDCoeff_LQR.i, hPIDCoeff_LQR.d);

    private double lastTime = 0;
    private double lastRateDerivative = 0;
    private double lastDesiredAcceleration = 0;
    private double lastWheelDemand = 0;
    private Vector lastFriction = new Vector(0, 0, 0);
    private double lastLoopSeconds;
    private double lastFeedforwardScale = 1;
    private double lastCorrectionScale = 1;
    private double currentT = 0;
    private double currentS = 0;
    private double lastAlongError = 0;
    private double lastCrossError = 0;
    private double lastHeadingError = 0;
    private double lastAlongVelocityError = 0;
    private double lastCrossVelocityError = 0;
    private double lastHeadingVelocityError = 0;
    private double lastPathScale = 1;
    private double lastProfileRate = 1;
    private double crossIntegralPower = 0;
    private double headingIntegralPower = 0;
    private double trackingTime = 0;
    private double crossSquaredTime = 0;
    private double headingSquaredTime = 0;
    private double maxCrossError = 0;
    private double maxHeadingError = 0;
    private double settling = 0;//0 while the path is still being followed, 1 once only the endpoint is left
    private double lastPidAuthority = 0;//how much of the PID trim is currently allowed through
    private boolean profileDone = false;
    private boolean started = false;
    private Pose targetPose = new Pose();

    public LQRSplineFollower(Spline trajectory, Telemetry telemetry) {
        this(trajectory, telemetry, 0, 0);
    }

    /**
     * @param startVelocity how fast the robot already is along the path, cm/s
     * @param endVelocity   how fast it should still be at the end, cm/s. Anything above 0 means this
     *                      path runs into another one: the follower then stops planning an endgame at
     *                      all and finishes the moment the path is covered, instead of braking to a
     *                      standstill and settling on a point it is only going to leave again
     */
    public LQRSplineFollower(Spline trajectory, Telemetry telemetry, double startVelocity, double endVelocity) {
        this(trajectory, telemetry, startVelocity, endVelocity, PlanningSettings.capture());
    }

    final PlanningSettings planningSettings;

    LQRSplineFollower(Spline trajectory, Telemetry telemetry, double startVelocity, double endVelocity,
                      PlanningSettings settings) {
        planningSettings = settings;
        this.trajectory = trajectory;
        this.telemetry = telemetry;
        this.endVelocity = Math.max(0, endVelocity);
        //the profile slows down for curves on its own, there is no single max velocity to set
        PathMotionProfile.Limits limits = settings.limits;
        profile = new PathMotionProfile(trajectory, limits, startVelocity, this.endVelocity,
                settings.smoothingSeconds, settings.maxJerk);
        profileClock = new ProfileClock(profile);
        projection = new LocalPathProjection(trajectory);
        projectionStops = trajectory.getMandatoryStops();
        headingDerivativeStep = Math.max(1e-3, trajectory.getLength() / Math.max(2, limits.samples));
        xPid.reset();
        yPid.reset();
        hPid.reset();
        timer.reset();
    }

    /**
     * the robot limits the profile plans with, as they stand right now on the dashboard
     */
    public static PathMotionProfile.Limits currentLimits() {
        return PlanningSettings.capture().limits;
    }

    /** Captured on the requesting thread, never read piecemeal by a queued planner. */
    static final class PlanningSettings {
        final PathMotionProfile.Limits limits;
        final double smoothingSeconds, maxJerk;
        private final double[] configuration;

        private PlanningSettings(double[] c, double voltage) {
            configuration = c;
            limits = new PathMotionProfile.Limits(c[0] / DrivePhysics.dutyScale(c[1], voltage),
                    c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10],
                    c[11], c[12], c[13], (int) c[14], c[15], c[16]);
            smoothingSeconds = c[17];
            maxJerk = c[18];
        }

        static PlanningSettings capture() {
            return new PlanningSettings(new double[]{profilePowerBudget, modelReferenceVoltage,
                    forwardKS, forwardKV, forwardKA, strafeKS, strafeKV, strafeKA,
                    headingKS, headingKV, headingKA, maxAcceleration, maxDeceleration,
                    maxLateralAcceleration, profileSamples, frictionVelocityDeadband,
                    frictionOmegaDeadband, profileSmoothingSeconds, maxProfileJerk}, Globals.voltage);
        }

        /**
         * Reusable while the calibration is unchanged and the plan's feedforward, at today's battery
         * voltage, still leaves planCorrectionReserve of full duty for feedback. A voltage drop scales
         * that demand to profilePowerBudget * plannedVoltage / currentVoltage, so a budget that already
         * uses the reserve (e.g. 0.95 with a 0.10 reserve) is replanned on any drop.
         */
        boolean isCurrent() {
            PlanningSettings now = capture();
            if (!Arrays.equals(configuration, now.configuration)) return false;
            if (now.limits.powerBudget >= limits.powerBudget) return true;
            double dutyNow = configuration[0] * limits.powerBudget / now.limits.powerBudget;
            return dutyNow <= 1 - Math.max(0, Math.min(1, planCorrectionReserve));
        }
    }

    /**
     * @return the power vector in ROBOT frame (x = strafe, y = forward, heading = turn), ready for the chassis
     */
    /**
     * The caller skipped this follower for a while (e.g. braking through invalid odometry). The next
     * default-clock update then advances by one ordinary loop, not by the whole hold, so the reference
     * resumes where it paused instead of jumping ahead of the braked robot; the lag and cross-track
     * slowdown absorb the speed lost while braking. Callers that pass their own per-loop dt already
     * behave this way. Ordinary scheduler delays are not capped: only an explicit resync does this.
     */
    public void resynchronizeClock() {
        if (!started) return;
        double loop = Double.isFinite(lastLoopSeconds) && lastLoopSeconds > 0 ? Math.min(lastLoopSeconds, 0.05) : 0.02;
        lastTime = timer.seconds() - loop;
    }

    public Vector getMotorPower(Pose robotPose, Vector robotVelocity) {
        if (!started) {
            timer.reset();
            lastTime = 0;
            started = true;
        }
        double now = timer.seconds();
        double dt = Math.max(now - lastTime, 1e-3);
        lastTime = now;
        return getMotorPower(robotPose, robotVelocity, dt);
    }

    /** Explicit timestep for deterministic simulation and callers with their own control clock. */
    public Vector getMotorPower(Pose robotPose, Vector robotVelocity, double dt) {
        if (!Double.isFinite(dt) || dt <= 0) throw new IllegalArgumentException("dt must be positive");
        lastLoopSeconds = dt;
        elapsedSeconds += dt;

        // The profile is paused while the robot falls behind the moving target (bump, slip, wall)
        // so the reference can't run away; it resumes as the along-track error shrinks
        double lag = Math.max(0, lastAlongError);
        double lagScale = Range.clip(2.0 - lag / Math.max(alongLagTolerance, 1e-6), 0, 1);
        ProfileClock.Step step = profileClock.advance(lagScale * lastPathScale, dt,
                pathScaleRiseRate, pathScaleDropRate, pathRateResponseSeconds);
        lastProfileRate = step.rate;
        lastRateDerivative = step.rateDerivative;
        PathMotionProfile.State state = step.state;
        profileDone = state.done;
        currentS = state.position;
        currentT = trajectory.getTAtLength(currentS);
        double desiredPathVelocity = step.velocity;
        lastDesiredVelocity = desiredPathVelocity;
        double desiredPathAcceleration = step.acceleration;
        lastDesiredAcceleration = desiredPathAcceleration;

        Vector targetPoint = trajectory.calculate(currentT);
        Vector tangent = Vector.polar(1, trajectory.firstDerivative(currentT).getRelativeHeading());
        Vector normal = new Vector(-tangent.getY(), tangent.getX());
        // Keep the feasible time profile for propulsion, but steer toward the nearby curve rather
        // than a point further around the bend. Never project through an upcoming mandatory stop.
        double maximumProjection = trajectory.getLength();
        // The nearest upcoming stop, whatever order a Spline implementation returns them in.
        for (double stop : projectionStops) {
            if (stop > currentS + 1e-6 && stop < maximumProjection) maximumProjection = stop;
        }
        closestS = projection.update(robotPose.toVec(), Math.max(20, 2 * robotVelocity.getMagnitude() * dt + 5),
                maximumProjection);
        double correctionT = state.done ? currentT : trajectory.getTAtLength(closestS);
        Vector correctionPoint = state.done ? targetPoint : trajectory.calculate(correctionT);
        Vector correctionTangent = Vector.polar(1, trajectory.firstDerivative(correctionT).getRelativeHeading());
        Vector correctionNormal = new Vector(-correctionTangent.getY(), correctionTangent.getX());
        double targetHeading = trajectory.heading(correctionT);
        double curvature = trajectory.curvatureOfThePath(currentT);
        double headingRate = PathMotionProfile.headingRate(trajectory, currentS, headingDerivativeStep);
        double desiredOmega = headingRate * desiredPathVelocity;
        double desiredAlpha = PathMotionProfile.headingSecondRate(trajectory, currentS, headingDerivativeStep)
                * desiredPathVelocity * desiredPathVelocity + headingRate * desiredPathAcceleration;

        Vector positionError = targetPoint.subtract(robotPose.toVec());
        Vector pathError = correctionPoint.subtract(robotPose.toVec());
        lastAlongError = (state.done ? 0 : currentS - closestS) + Vector.dot(pathError, correctionTangent);
        lastCrossError = Vector.dot(pathError, correctionNormal);

        double actualAlongVelocity = Vector.dot(robotVelocity, correctionTangent);
        lastActualAlongVelocity = actualAlongVelocity;
        double actualCrossVelocity = Vector.dot(robotVelocity, correctionNormal);
        lastAlongVelocityError = desiredPathVelocity - actualAlongVelocity;
        // For closest-point tracking the normal error derivative is -v_normal. The old moving-point
        // term -curvature*v_reference*alongError caused lateral kicks merely from schedule lag.
        lastCrossVelocityError = -actualCrossVelocity;
        lastHeadingError = Vector.wrapAngle(targetHeading - robotPose.getHeading(AngleUnit.RADIANS));
        lastHeadingVelocityError = desiredOmega - robotVelocity.getHeading();

        if (!state.done) {
            trackingTime += dt;
            crossSquaredTime += lastCrossError * lastCrossError * dt;
            headingSquaredTime += lastHeadingError * lastHeadingError * dt;
            maxCrossError = Math.max(maxCrossError, Math.abs(lastCrossError));
            maxHeadingError = Math.max(maxHeadingError, Math.abs(lastHeadingError));
        }

        if (readyForExternalEndgame()) {
            settling = 1;
            lastPidAuthority = 1;
            targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
            return new Vector(0, 0, 0);//SpeediDrive supplies the shared GoToPoint command.
        }

        // The terminal settle. Once the profile has run out of path the feedforward is zero and all
        // that is left are the LQR gains, worth about 0.02 power per cm and per degree. Breaking the
        // wheels loose from a standstill takes roughly 0.2, so any residual error under ~9cm / ~9deg
        // cannot move the robot at all: it stands there rocking against static friction until the
        // stuck detector times out, which is where the time at the end of a path goes.
        //a path that runs into the next one has no endgame: it is never supposed to arrive and stand still
        settling = (endVelocity <= 0 && (state.done || trajectory.getLength() - currentS <= positionTolerance))
                ? 1.0 - Math.min(1.0, desiredPathVelocity / Math.max(frictionVelocityDeadband, 1e-6))
                : 0;
        // Damping is dropped only under the speed where the reading really IS noise, not under the exit
        // tolerance: 0.26 power per rad/s of noise is what makes a robot buzz on the spot, but at
        // 14cm/s the robot is genuinely moving, and a settle that cannot see that overshoots and comes
        // back instead of stopping. frictionVelocityDeadband is the same "not really moving" speed the
        // static friction feedforward fades out over
        boolean translationIsSlow = settling > 0 && robotVelocity.getMagnitude() <= frictionVelocityDeadband;
        boolean headingIsSlow = settling > 0 && Math.abs(Math.toDegrees(robotVelocity.getHeading())) <= angularVelocityTolerance;
        double alongVelocityFeedback = translationIsSlow ? 0 : lastAlongVelocityError;
        double crossVelocityFeedback = translationIsSlow ? 0 : lastCrossVelocityError;
        double headingVelocityFeedback = headingIsSlow ? 0 : lastHeadingVelocityError;

        // Handing the endgame to the PID. For most of the path the LQR feedforward does the work and a
        // PID stiff enough to close the last centimeter would only fight it, so the trim is held at
        // zero and kept reset - an I term that spent the whole path winding up would arrive at the
        // endpoint already saturated. Over the tail it ramps in, and past the end of the path it owns
        // the correction outright. The heading may keep a slice of its P and D the whole way, since a
        // heading that lags along the path is worth trimming, but never its I term
        double progress = trajectory.getLength() <= 1e-6 ? 1 : Range.clip(currentS / trajectory.getLength(), 0, 1);
        lastPidAuthority = endVelocity > 0 || externalEndgame ? 0
                : settling > 0 ? 1
                  : Range.clip((progress - pidHandoverFraction) / Math.max(1.0 - pidHandoverFraction, 1e-6), 0, 1);
        double remainingDistance = trajectory.getLength() - currentS;
        if (settling <= 0)
            lastPidAuthority = Math.min(lastPidAuthority,
                    FollowerResponse.demand(pidHandoverDistance - remainingDistance, 0, pidHandoverDistance));
        double headingAuthority = Math.max(lastPidAuthority, Range.clip(headingPidAuthorityOnPath, 0, 1));
        if (lastPidAuthority <= 0) {
            xPid.reset();
            yPid.reset();
            hPid.clearTotalError();
            if (headingAuthority <= 0) hPid.reset();
        }
        xPid.setPIDF(xyPIDCoeff_LQR.p * lastPidAuthority, xyPIDCoeff_LQR.i * lastPidAuthority, xyPIDCoeff_LQR.d * lastPidAuthority, 0);
        yPid.setPIDF(xyPIDCoeff_LQR.p * lastPidAuthority, xyPIDCoeff_LQR.i * lastPidAuthority, xyPIDCoeff_LQR.d * lastPidAuthority, 0);
        hPid.setPIDF(hPIDCoeff_LQR.p * headingAuthority, hPIDCoeff_LQR.i * lastPidAuthority, hPIDCoeff_LQR.d * headingAuthority, 0);

        double heading = robotPose.getHeading(AngleUnit.RADIANS);

        Vector desiredVelocityRobot = tangent.scalarMultiply(desiredPathVelocity).rotate(heading);
        Vector desiredAccelerationRobot = tangent.scalarMultiply(desiredPathAcceleration)
                .add(normal.scalarMultiply(curvature * desiredPathVelocity * desiredPathVelocity))
                .rotate(heading);
        Vector velocityFeedforward = new Vector(
                strafeKV * desiredVelocityRobot.getX(),
                forwardKV * desiredVelocityRobot.getY());
        Vector accelerationFeedforward = new Vector(
                strafeKA * desiredAccelerationRobot.getX(),
                forwardKA * desiredAccelerationRobot.getY());
        Vector dynamicFeedforward = velocityFeedforward.add(accelerationFeedforward);

        //LQR state feedback in path coordinates + the PID trim on the raw field/heading errors
        double lqrAuthority = 1 - lastPidAuthority;
        double alongPower = lqrAuthority * (alongKPosition * lastAlongError + alongKVelocity * alongVelocityFeedback);
        double crossBasePower = lqrAuthority * (crossKPosition * lastCrossError + crossKVelocity * crossVelocityFeedback);
        double headingDynamicPower = headingKV * desiredOmega + headingKA * desiredAlpha;
        double headingCorrectionPower = lqrAuthority * (headingKPosition * lastHeadingError + headingKVelocity * headingVelocityFeedback)
                + hPid.calculate(-lastHeadingError, 0);
        if (settling > 0) {
            double decay = Math.exp(-Math.max(0, pathIntegralLeak) * dt);
            crossIntegralPower *= decay;
            headingIntegralPower *= decay;
        }

        double pathIntegralAuthority = 1.0 - Math.max(settling, lastPidAuthority);
        double crossPower = crossBasePower + pathIntegralAuthority * crossIntegralPower;
        //the integral free heading demand, kept so the anti windup check below does not see the
        //integral twice the way the cross axis never does
        double headingBasePower = headingDynamicPower + headingCorrectionPower;
        headingCorrectionPower += pathIntegralAuthority * headingIntegralPower;
        double headingPower = headingDynamicPower + headingCorrectionPower;
        Vector pidCorrectionField = new Vector(
                Range.clip(xPid.calculate(-positionError.getX(), 0), -maxCorrectionPower, maxCorrectionPower),
                Range.clip(yPid.calculate(-positionError.getY(), 0), -maxCorrectionPower, maxCorrectionPower));

        double requestedCrossPower = crossPower;
        alongPower = Range.clip(alongPower, -maxCorrectionPower, maxCorrectionPower);
        crossPower = Range.clip(crossPower, -maxCorrectionPower, maxCorrectionPower);

        // Slow for sustained geometric deviation, not a large damping command/noisy velocity sample.
        double errorDemand = Math.max(
                normalizedDemand(Math.abs(lastCrossError), crossTrackSlowdownStart, crossTrackSlowdownEnd),
                normalizedDemand(Math.abs(Math.toDegrees(lastHeadingError)), headingSlowdownStart, headingSlowdownEnd));
        double minimumPathScale = Range.clip(minPathSpeedScale, 0, 1);
        double targetPathScale = 1.0 - errorDemand * (1.0 - minimumPathScale);
        // ProfileClock slews the complete rate, including lag and actuator saturation.
        lastPathScale = Range.clip(targetPathScale, minimumPathScale, 1);

        // The settle supplies the static friction the feedforward no longer covers, aimed not at the
        // error itself but at where the robot is PREDICTED to stop (error minus the braking glide, the
        // same v^2/(2a) the go-to-point braking uses). That makes it cancel itself: the moment cutting
        // power would leave the robot on target the term drops to zero, so the last centimeters close
        // in a single move instead of hunting around the endpoint.
        Vector settleAssist = new Vector(0, 0, 0);
        if (settling > 0 && terminalBreakawayPower > 0) {
            Vector velocityRobot = translationIsSlow ? new Vector(0, 0, 0) : robotVelocity.rotate(heading);
            Vector errorRobot = positionError.rotate(heading);
            double push = terminalBreakawayPower * settling;
            settleAssist = new Vector(
                    push * Range.clip((errorRobot.getX() - glide(velocityRobot.getX(), lateralDeceleration)) / Math.max(positionTolerance, 1e-6), -1, 1),
                    push * Range.clip((errorRobot.getY() - glide(velocityRobot.getY(), forwardDeceleration)) / Math.max(positionTolerance, 1e-6), -1, 1));
            double omega = headingIsSlow ? 0 : robotVelocity.getHeading();
            double headingGlide = headingBrakingDeceleration > 0
                    ? glide(omega, headingBrakingDeceleration)
                    : DrivePhysics.stoppingDistance(omega, headingKS, headingKV, headingKA);
            headingPower += push * Range.clip((lastHeadingError - headingGlide)
                    / Math.max(Math.toRadians(headingTolerance), 1e-6), -1, 1);
        }

        Vector correctionRobot = correctionTangent.scalarMultiply(alongPower).add(correctionNormal.scalarMultiply(crossPower)).add(pidCorrectionField).rotate(heading);
        double frictionAuthority = 1.0 - settling;
        // Feedforward describes intended motion. Feeding measured slip/correction back into kS
        // amplified lateral noise, especially with the large calibrated strafe kS.
        Vector friction = new Vector(
                frictionAuthority * strafeKS * Range.clip(desiredVelocityRobot.getX() / Math.max(frictionVelocityDeadband, 1e-6), -1, 1),
                frictionAuthority * forwardKS * Range.clip(desiredVelocityRobot.getY() / Math.max(frictionVelocityDeadband, 1e-6), -1, 1),
                frictionAuthority * headingKS * Range.clip(desiredOmega / Math.max(frictionOmegaDeadband, 1e-6), -1, 1));
        friction = new Vector(
                FollowerResponse.smooth(lastFriction.getX(), friction.getX(), dt, frictionResponseSeconds),
                FollowerResponse.smooth(lastFriction.getY(), friction.getY(), dt, frictionResponseSeconds),
                FollowerResponse.smooth(lastFriction.getHeading(), friction.getHeading(), dt, frictionResponseSeconds));
        lastFriction = friction;
        Vector feedback = correctionRobot.add(settleAssist);
        feedback.setHeading(headingPower - headingDynamicPower);
        Vector feedforward = dynamicFeedforward.add(friction);
        feedforward.setHeading(headingDynamicPower + friction.getHeading());
        // Convert BOTH feedback and feedforward before wheel allocation; anti-windup stays in model units.
        double dutyScale = DrivePhysics.dutyScale(modelReferenceVoltage, Globals.voltage);
        MecanumPowerAllocator.Result allocation = MecanumPowerAllocator.allocate(
                feedback.scalarMultiply(dutyScale), feedforward.scalarMultiply(dutyScale), maxHeadingPower,
                Math.max(lastPidAuthority, errorDemand));
        lastWheelDemand = allocation.requestedWheelDemand;
        lastFeedforwardScale = allocation.feedforwardScale;
        lastCorrectionScale = allocation.correctionScale;
        if (lastFeedforwardScale < 1 || lastCorrectionScale < 1) {
            lastPathScale = Math.min(lastPathScale,
                    Math.max(minimumPathScale, Math.sqrt(lastFeedforwardScale)));
            // The trim must not accumulate an unreachable command behind the wheel limiter.
            xPid.clearTotalError();
            yPid.clearTotalError();
            hPid.clearTotalError();
        }
        Vector rejected = feedback.add(feedforward).subtract(allocation.power.scalarDivide(dutyScale));
        double rejectedCross = requestedCrossPower - crossPower
                + Vector.dot(rejected.rotate(-heading), correctionNormal);
        if (settling <= 0) {
            crossIntegralPower = updateIntegralPower(crossIntegralPower, lastCrossError, crossBasePower,
                    crossIntegralGain, crossIntegralPowerLimit, maxCorrectionPower, dt, rejectedCross);
            headingIntegralPower = updateIntegralPower(headingIntegralPower, lastHeadingError,
                    headingBasePower, headingIntegralGain,
                    headingIntegralPowerLimit, maxHeadingPower, dt, rejected.getHeading());
        }
        targetPose = new Pose(correctionPoint, targetHeading);
        return allocation.power;
    }

    public boolean isFinished(Pose robotPose, Vector robotVelocity) {
        // Check the supplied pose, not cached errors from the previous control update. A moving
        // handover needs geometric arrival but deliberately does not require coming to rest.
        Vector endpointError = trajectory.calculate(1).subtract(robotPose.toVec());
        double endpointHeadingError = Vector.wrapAngle(trajectory.heading(1) - robotPose.getHeading(AngleUnit.RADIANS));
        if (endVelocity > 0) return profileDone && endpointError.getMagnitude() <= positionTolerance
                && Math.abs(Math.toDegrees(endpointHeadingError)) <= headingTolerance;
        return profileDone &&
                endpointError.getMagnitude() <= (externalEndgame
                        ? endgamePositionTolerance : positionTolerance) &&
                Math.abs(Math.toDegrees(endpointHeadingError)) <= (externalEndgame
                        ? endgameHeadingTolerance : headingTolerance) &&
                robotVelocity.getMagnitude() <= (externalEndgame
                        ? org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.velocityThreshold : velocityTolerance) &&
                Math.abs(Math.toDegrees(robotVelocity.getHeading())) <= angularVelocityTolerance;
    }

    /**
     * 0 while the path is still being followed, 1 once only the endpoint is left to close
     */
    public double getSettling() {
        return settling;
    }

    /**
     * distance from the point the follower is currently aiming at, in cm
     */
    public double getPositionError() {
        return Math.hypot(lastAlongError, lastCrossError);
    }

    public double getHeadingErrorInDegrees() {
        return Math.toDegrees(lastHeadingError);
    }

    /**
     * how long the motion profile expects the whole path to take, in seconds
     */
    public double getPlannedDuration() {
        return profile.getDuration();
    }

    public double getLastLoopSeconds() { return lastLoopSeconds; }

    public double percentageOfTrajectoryThatIsDone() {
        if (trajectory.getLength() <= 1e-6) return 100;
        return Range.clip(currentS / trajectory.getLength() * 100.0, 0, 100);
    }

    /**
     * The dashboard sorts telemetry by key, so the keys are numbered: that is the only way to keep
     * related values next to each other and in the order they are worth reading. Section 1 belongs to
     * the opmode; this method owns 2 (tracking, what Step 8 watches) through 7. Values that are only
     * ever read as a pair share a row; values worth plotting over time stay single so the dashboard
     * can graph them.
     */
    public void telemetry(boolean updated) {
        double crossRms = trackingTime <= 0 ? 0 : Math.sqrt(crossSquaredTime / trackingTime);
        double headingRms = trackingTime <= 0 ? 0 : Math.toDegrees(Math.sqrt(headingSquaredTime / trackingTime));

        //2 TRACKING: how well the path is being followed
        telemetry.addData("2.1 cross err (cm)", lastCrossError);
        telemetry.addData("2.2 cross RMS / peak (cm)", "%.2f / %.2f", crossRms, maxCrossError);
        telemetry.addData("2.3 heading err (deg)", Math.toDegrees(lastHeadingError));
        telemetry.addData("2.4 heading RMS / peak (deg)", "%.2f / %.2f", headingRms, Math.toDegrees(maxHeadingError));
        telemetry.addData("2.5 along err (cm)", lastAlongError);
        telemetry.addData("2.6 vel err along / cross / head", "%.1f / %.1f / %.1f",
                lastAlongVelocityError, lastCrossVelocityError, Math.toDegrees(lastHeadingVelocityError));

        //3 POWER: whether the wheels can deliver what was asked for. Allocations at 1 mean they can
        if (readyForExternalEndgame()) telemetry.addData("3.1 alloc ff / corr", "GoToPoint chassis normalization");
        else telemetry.addData("3.1 alloc ff / corr", "%.2f / %.2f", lastFeedforwardScale, lastCorrectionScale);
        telemetry.addData("3.2 requested wheel power", lastWheelDemand);
        telemetry.addData("3.3 friction strafe / head", "%.3f / %.3f", lastFriction.getX(), lastFriction.getHeading());

        //4 SPEED: the plan, and how much of it the follower is currently allowing itself
        telemetry.addData("4.1 path speed scale", lastPathScale);
        telemetry.addData("4.2 profile rate / rate d/dt", "%.3f / %.3f", lastProfileRate, lastRateDerivative);
        telemetry.addData("4.3 speed want / have (cm/s)", "%.1f / %.1f", lastDesiredVelocity, lastActualAlongVelocity);
        telemetry.addData("4.4 desired accel (cm/s2)", lastDesiredAcceleration);
        telemetry.addData("4.5 plan peak (cm/s) / duration (s)", "%.1f / %.2f", profile.getPeakVelocity(), profile.getDuration());
        telemetry.addData("4.6 s / closest s / t", "%.1f / %.1f / %.3f", currentS, closestS, currentT);
        telemetry.addData("4.7 elapsed (s)", elapsedSeconds);
        telemetry.addData("4.8 nominal profile smoothed", profile.isSmoothed());
        //ticks where no allowed clock rate fitted the wheel limits; should stay 0
        telemetry.addData("4.9 clock limit misses", profileClock.limitMisses());

        //5 ENDGAME: the controllers that take over at the end of the path
        telemetry.addData("5.1 settling", settling);
        telemetry.addData("5.0 endpoint controller", readyForExternalEndgame() ? "GoToPoint" : "LQR");
        telemetry.addData("5.2 PID authority", lastPidAuthority);
        telemetry.addData("5.3 integral cross / head", "%.4f / %.4f", crossIntegralPower, headingIntegralPower);

        //6 HEALTH: check these first when a number above looks impossible
        telemetry.addData("6.1 loop (ms)", 1000 * lastLoopSeconds);
        telemetry.addData("6.2 battery (V)", "%.2f %s", Globals.voltage,
                Globals.lastVoltageReadingValid ? "" : "INVALID SENSOR (raw " + Globals.lastVoltageReading + "), using retained value");
        telemetry.addData("6.3 model voltage (V)", modelReferenceVoltage == 0 ? "UNKNOWN: recalibrate to enable compensation" : modelReferenceVoltage);

        //7 TARGET: where the follower is currently aiming
        telemetry.addData("7.1 target", targetPose);
        if (!updated) telemetry.update();
    }

    // How far the robot still travels after the power is cut, the same v^2/(2a) the go-to-point
    // physical braking uses. Below the exit tolerances it is smaller than the tolerance itself, so the
    // callers zero the velocity there instead of feeding squared sensor noise into the settle
    private static double glide(double velocity, double deceleration) {
        if (deceleration <= 1e-6) return 0;
        return Math.signum(velocity) * velocity * velocity / (2.0 * deceleration);
    }

    private double updateIntegralPower(double current, double error, double basePower,
                                       double gain, double limit, double maxPower, double dt, double rejectedPower) {
        double leaked = current * Math.exp(-Math.max(0, pathIntegralLeak) * dt);
        double delta = gain * error * dt;
        if (delta * rejectedPower > 1e-9 ||
                (Math.abs(basePower + leaked) >= maxPower && Math.signum(delta) == Math.signum(basePower + leaked)))
            return leaked;
        return Range.clip(leaked + delta, -Math.abs(limit), Math.abs(limit));
    }

    private double normalizedDemand(double value, double start, double end) {
        return FollowerResponse.demand(value, start, end);
    }


    // LQR implementation details. Public nested types are reused by its straight-line calibration.

    // PathMotionProfile
    /**
     * Arc-length profile constrained by grip, acceleration, and the combined mecanum wheel demand.
     * Each interval reserves power for kS + kV*v + kA*(tangent*a + normal*curvature*v*v),
     * including heading acceleration h''*v*v + h'*a. The sum of absolute robot-axis powers
     * bounds every mixed wheel power. Costs are bounded over each interval before planning.
     */
    public static final class PathMotionProfile {
        // Lives inside the profile so tools that extract this class on its own still compile it.
        private static void checkPlanningInterrupted() {
            if (Thread.currentThread().isInterrupted())
                throw new java.util.concurrent.CancellationException("Path planning interrupted");
        }

        private static final double REST_VELOCITY = 1;//cm/s, below this a boundary speed is standstill plus noise
        private final double length;
        private final double[] distances;
        private final double[] velocities;
        private final double[] times;
        //the path geometry at five points of every interval, checked with the wheel model below
        private final Sample[][] samples;
        private final Limits limits;
        private final Spline trajectory;
        private final double derivativeStep;
        private double duration;
        private double peakVelocity;
        private final double finalVelocity;
        private double smoothWindow, timeScale = 1;
        private double[] integralPosition, secondIntegralPosition;

        public PathMotionProfile(double length, double maxVelocity, double acceleration, double deceleration) {
            this(Math.max(0, length), Math.abs(maxVelocity), acceleration, deceleration, null, null, 0, 0);
        }

        public PathMotionProfile(Spline trajectory, Limits limits) {
            this(trajectory, limits, 0, 0);
        }

        public PathMotionProfile(Spline trajectory, Limits limits, double startVelocity, double endVelocity) {
            this(trajectory.getLength(), Double.POSITIVE_INFINITY, limits.maxAcceleration,
                    limits.maxDeceleration, trajectory, limits, startVelocity, endVelocity);
        }

        /** Smooth rest-to-rest motion in time, then recheck power/grip at the resulting positions.
         * Nonzero boundary speeds and mandatory interior stops retain their original timing: averaging
         * through a zero-speed corner would erase its stop and is not physically valid.
         */
        public PathMotionProfile(Spline trajectory, Limits limits, double startVelocity, double endVelocity,
                                 double smoothingSeconds, double maxJerk) {
            this(trajectory, limits, startVelocity, endVelocity);
            if (!Double.isFinite(smoothingSeconds) || smoothingSeconds < 0 || !Double.isFinite(maxJerk) || maxJerk <= 0)
                throw new IllegalArgumentException("Invalid profile smoothing/jerk settings");
            //"at rest" has to mean rest to within sensor noise. The entry speed is measured, and a standing
            //robot still reports a few tenths of a cm/s, so an exact == 0 test let the SIGN of that noise
            //decide whether a path was smoothed at all - the same path smoothed on one run and not the next
            boolean restToRest = Math.abs(startVelocity) < REST_VELOCITY && Math.abs(endVelocity) < REST_VELOCITY;
            if (smoothingSeconds > 0 && restToRest && length > 1e-6
                    && trajectory.getMandatoryStops().length == 0)
                smooth(smoothingSeconds, maxJerk);
        }

        private void smooth(double window, double maxJerk) {
            smoothWindow = window;
            integralPosition = new double[times.length];
            secondIntegralPosition = new double[times.length];
            for (int i = 1; i < times.length; i++) {
                double dt = times[i] - times[i - 1], a = (velocities[i] - velocities[i - 1]) / dt;
                integralPosition[i] = integralPosition[i - 1] + distances[i - 1] * dt
                        + velocities[i - 1] * dt * dt / 2 + a * dt * dt * dt / 6;
                secondIntegralPosition[i] = secondIntegralPosition[i - 1] + integralPosition[i - 1] * dt
                        + distances[i - 1] * dt * dt / 2 + velocities[i - 1] * dt * dt * dt / 6
                        + a * dt * dt * dt * dt / 24;
            }
            double unscaledDuration = duration + 2 * window;
            // Time convolution changes where speed occurs. Check the new geometry, rather than assuming
            // averaging preserves a spatial speed limit. Uniform time dilation scales v/a/jerk consistently.
            int count = Math.max(4000, (int) Math.ceil(unscaledDuration / Math.min(.005, window / 12)));
            double requiredScale = 1, peak = 0;
            Sample[] checkedGeometry = new Sample[count + 1];
            double[] checkedVelocity = new double[count + 1], checkedAcceleration = new double[count + 1];
            for (int i = 0; i <= count; i++) {
                checkPlanningInterrupted();
                double t = unscaledDuration * i / count;
                State state = smoothState(t);
                // The same signed wheel check the planning passes use, so smoothing is held to the
                // commands the follower will actually send, grip and acceleration limits included.
                checkedGeometry[i] = sampleAt(trajectory, state.position, derivativeStep);
                checkedVelocity[i] = state.velocity;
                checkedAcceleration[i] = state.acceleration;
                requiredScale = Math.max(requiredScale, fitScale(checkedGeometry[i], state.velocity, state.acceleration));
                double jerk = (rawVelocity(t) - 2 * rawVelocity(t - window) + rawVelocity(t - 2 * window)) / (window * window);
                requiredScale = Math.max(requiredScale, Math.cbrt(Math.abs(jerk) / maxJerk));
                peak = Math.max(peak, state.velocity);
            }
            double scale = requiredScale * 1.005; // Small numerical margin for the sampled geometry checks.
            // Braking can cancel velocity terms, so slowing the whole profile down is not guaranteed to
            // keep every sample inside the limits the way it was when all costs were added. Only a scale
            // that has actually been checked at every sample is ever applied.
            boolean verified = false;
            for (int attempt = 0; attempt < 100 && !verified && Double.isFinite(scale); attempt++) {
                checkPlanningInterrupted();
                verified = true;
                for (int i = 0; i <= count && verified; i++)
                    verified = fits(limits, checkedGeometry[i], checkedVelocity[i] / scale,
                            checkedAcceleration[i] / (scale * scale));
                if (!verified) scale *= 1.01;
            }
            if (!verified)
                throw new IllegalArgumentException("Smoothed profile cannot fit the drive limits");
            timeScale = scale;
            duration = unscaledDuration * timeScale;
            peakVelocity = peak / timeScale;
        }

        private int interval(double time) {
            int low = 0, high = times.length - 1;
            while (low < high - 1) {
                int mid = (low + high) / 2;
                if (times[mid] <= time) low = mid; else high = mid;
            }
            return low;
        }

        private double primitive(double time, boolean twice) {
            if (time <= 0) return 0;
            int end = times.length - 1;
            if (time >= times[end]) {
                double dt = time - times[end];
                return twice ? secondIntegralPosition[end] + integralPosition[end] * dt + length * dt * dt / 2
                        : integralPosition[end] + length * dt;
            }
            int i = interval(time);
            double dt = time - times[i], a = (velocities[i + 1] - velocities[i]) / (times[i + 1] - times[i]);
            return twice ? secondIntegralPosition[i] + integralPosition[i] * dt + distances[i] * dt * dt / 2
                    + velocities[i] * dt * dt * dt / 6 + a * dt * dt * dt * dt / 24
                    : integralPosition[i] + distances[i] * dt + velocities[i] * dt * dt / 2 + a * dt * dt * dt / 6;
        }

        private double rawPosition(double t) { return t <= 0 ? 0 : rawState(t).position; }
        private double rawVelocity(double t) { return t <= 0 ? 0 : rawState(t).velocity; }

        private State smoothState(double t) {
            double w = smoothWindow, divisor = w * w;
            double s = (primitive(t, true) - 2 * primitive(t - w, true) + primitive(t - 2 * w, true)) / divisor;
            double v = (primitive(t, false) - 2 * primitive(t - w, false) + primitive(t - 2 * w, false)) / divisor;
            double a = (rawPosition(t) - 2 * rawPosition(t - w) + rawPosition(t - 2 * w)) / divisor;
            return new State(Math.max(0, Math.min(length, s)), Math.max(0, v), a, false);
        }

        public boolean isSmoothed() { return smoothWindow > 0; }

        private PathMotionProfile(double pathLength, double maxVelocity, double acceleration, double deceleration,
                                  Spline trajectory, Limits limits, double startVelocity, double endVelocity) {
            if (!Double.isFinite(pathLength) || pathLength < 0 || !Double.isFinite(acceleration) || !Double.isFinite(deceleration) || !(acceleration > 0) || !(deceleration > 0))
                throw new IllegalArgumentException("Path length and acceleration limits must be finite and positive");
            if (!Double.isFinite(startVelocity) || !Double.isFinite(endVelocity) || startVelocity < 0 || endVelocity < 0)
                throw new IllegalArgumentException("Entry and exit speeds must be finite and nonnegative");
            if (limits == null && (!Double.isFinite(maxVelocity) || maxVelocity <= 0))
                throw new IllegalArgumentException("Maximum speed must be finite and positive");
            this.length = pathLength;
            this.limits = limits;
            this.trajectory = trajectory;
            derivativeStep = Math.max(1e-3, pathLength / (limits == null ? 100 : Math.max(2, limits.samples)));
            TreeSet<Double> nodes = new TreeSet<>();
            int count = limits == null ? 100 : Math.max(2, limits.samples);
            for (int i = 0; i <= count; i++) nodes.add(length * i / count);
            double[] stops = trajectory == null ? new double[0] : trajectory.getMandatoryStops();
            for (double stop : stops) {
                if (!Double.isFinite(stop) || stop <= 0 || stop >= length)
                    throw new IllegalArgumentException("Interior stops must lie inside the path");
                nodes.add(stop);
            }
            distances = new double[nodes.size()];
            int index = 0;
            for (double node : nodes) distances[index++] = node;
            velocities = new double[distances.length];
            times = new double[distances.length];
            samples = new Sample[Math.max(0, distances.length - 1)][];
            if (length <= 1e-6) {
                duration = peakVelocity = finalVelocity = 0;
                return;
            }
            Arrays.fill(velocities, maxVelocity);

            for (int i = 0; i < samples.length; i++) {
                checkPlanningInterrupted();
                if (trajectory != null) {
                    // Quarter-interval samples also catch peaks between the velocity nodes.
                    samples[i] = new Sample[5];
                    for (int j = 0; j <= 4; j++) {
                        double s = distances[i] + (distances[i + 1] - distances[i]) * j / 4.0;
                        samples[i][j] = sampleAt(trajectory, s, derivativeStep);
                    }
                }
                double cap = limits == null ? maxVelocity : cruiseCap(limits, samples[i]);
                velocities[i] = Math.min(velocities[i], cap);
                velocities[i + 1] = Math.min(velocities[i + 1], cap);
            }
            velocities[0] = Math.min(velocities[0], Math.max(0, startVelocity));
            velocities[velocities.length - 1] = Math.min(velocities[velocities.length - 1], Math.max(0, endVelocity));
            for (double stop : stops) velocities[Arrays.binarySearch(distances, stop)] = 0;

            // Reducing a velocity in the braking pass can increase the next interval's acceleration.
            // Repeat both monotone passes until ALL adjacent pairs satisfy their common power budget.
            boolean converged = false;
            for (int pass = 0; pass < 1000; pass++) {
                checkPlanningInterrupted();
                double change = 0;
                for (int i = 1; i < velocities.length; i++) {
                    double old = velocities[i];
                    velocities[i] = reachable(velocities[i - 1], old, distances[i] - distances[i - 1],
                            acceleration, samples[i - 1], false);
                    change = Math.max(change, old - velocities[i]);
                }
                for (int i = velocities.length - 2; i >= 0; i--) {
                    double old = velocities[i];
                    velocities[i] = reachable(velocities[i + 1], old, distances[i + 1] - distances[i],
                            deceleration, samples[i], true);
                    change = Math.max(change, old - velocities[i]);
                }
                if (change < 1e-9) { converged = true; break; }
            }
            if (!converged) throw new IllegalArgumentException("Power-constrained profile did not converge");
            if (startVelocity > velocities[0] + 1e-4)
                throw new IllegalArgumentException("Entry speed exceeds the path braking/power limits; plan the whole chain before driving");
            double peak = velocities[0];
            for (int i = 1; i < velocities.length; i++) {
                double pair = velocities[i - 1] + velocities[i];
                if (!(pair > 1e-9))
                    throw new IllegalArgumentException("Power budget cannot move through this path interval");
                times[i] = times[i - 1] + 2 * (distances[i] - distances[i - 1]) / pair;
                peak = Math.max(peak, velocities[i]);
            }
            duration = times[times.length - 1];
            peakVelocity = peak;
            finalVelocity = velocities[velocities.length - 1];
        }

        /**
         * The fastest speed at the free end of an interval whose other end is fixed. braking: the free
         * end is the one the robot enters from, so the interval is driven decelerating into the fixed end.
         */
        private double reachable(double fixedVelocity, double cap, double ds, double mechanicalLimit,
                                 Sample[] interval, boolean braking) {
            if (cap <= fixedVelocity) return cap; // The other pass constrains this deceleration.
            double low = fixedVelocity;
            double high = Math.min(cap, Math.sqrt(fixedVelocity * fixedVelocity + 2 * mechanicalLimit * ds));
            for (int i = 0; i < 45; i++) {
                double v = (low + high) / 2;
                if (limits == null || intervalFits(interval, braking ? v : fixedVelocity, braking ? fixedVelocity : v, ds)) low = v;
                else high = v;
            }
            return low;
        }

        /** Whether the interval, driven at constant acceleration between the two speeds, fits at every sample. */
        private boolean intervalFits(Sample[] interval, double startVelocity, double endVelocity, double ds) {
            double a = (endVelocity * endVelocity - startVelocity * startVelocity) / (2 * ds);
            for (int j = 0; j < interval.length; j++) {
                //the speed the robot actually has at this sample, not just at the two ends
                double fraction = j / (double) (interval.length - 1);
                double v = Math.sqrt(Math.max(0, startVelocity * startVelocity + 2 * a * fraction * ds));
                if (!fits(limits, interval[j], v, a)) return false;
            }
            return true;
        }

        /**
         * Whether this motion, with its SIGNED acceleration, fits every limit the plan was built with.
         * Used by the profile clock. A single acceleration magnitude is not enough: at a given speed the
         * accelerations that fit form an interval that need not contain zero (entering a curve fast may
         * require at least some braking), so only the exact signed value can be checked.
         */
        public boolean fitsAt(double s, double velocity, double acceleration) {
            if (limits == null || samples.length == 0) return true;
            return fits(limits, sampleAt(trajectory, Math.max(0, Math.min(length, s)), derivativeStep),
                    velocity, acceleration);
        }

        public static double speedCapAt(Spline trajectory, Limits limits, double s) {
            if (trajectory.getLength() <= 1e-6) return 0;
            double ds = Math.max(1e-3, trajectory.getLength() / Math.max(2, limits.samples));
            return cruiseCap(limits, new Sample[]{sampleAt(trajectory, s, ds)});
        }

        // ---- The wheel model ------------------------------------------------------------------------
        // Every feasibility decision (cruise caps, both planning passes, smoothing, the retiming clock)
        // goes through fits()/accelRange(), and those compute the follower's OWN feedforward: kV*v,
        // kA times the tangential plus centripetal acceleration, and kS ramped in with the PLANNED
        // velocity of each axis exactly as the follower ramps it. Each axis command keeps its sign
        // and they are mixed into the four mecanum wheels (forward +- strafe +- heading), and it is
        // the absolute value of every wheel that has to fit the budget. So braking may cancel
        // velocity terms, but braking hard enough to reverse the torque is limited like driving is.

        /** Robot-frame path geometry at one arc length: travel direction, signed curvature, heading rates. */
        private static final class Sample {
            final double x, y, curvature, headingRate, headingSecondRate;

            Sample(double x, double y, double curvature, double headingRate, double headingSecondRate) {
                this.x = x;
                this.y = y;
                this.curvature = curvature;
                this.headingRate = headingRate;
                this.headingSecondRate = headingSecondRate;
            }
        }

        private static Sample sampleAt(Spline trajectory, double s, double ds) {
            double t = trajectory.getTAtLength(s);
            //atan2 tangent angles are CCW positive and headings CW positive: their sum is the travel
            //direction in the robot frame, x = strafe share, y = forward share
            double angle = trajectory.firstDerivative(t).getRelativeHeading() + trajectory.heading(t);
            return new Sample(Math.cos(angle), Math.sin(angle), trajectory.curvatureOfThePath(t),
                    headingRate(trajectory, s, ds), headingSecondRate(trajectory, s, ds));
        }

        /** The follower's static friction share: kS fades in with planned axis velocity. */
        private static double ramp(double velocity, double deadband) {
            return Math.max(-1, Math.min(1, velocity / Math.max(deadband, 1e-6)));
        }

        /**
         * The range of tangential accelerations whose four wheel commands all fit the budget at this
         * speed, intersected with maxAcceleration/maxDeceleration; null if not even holding the speed fits.
         */
        private static double[] accelRange(Limits limits, Sample g, double v) {
            double vx = g.x * v, vy = g.y * v, omega = g.headingRate * v;
            //each axis command at zero tangential acceleration...
            double strafe = limits.strafeKS * ramp(vx, limits.frictionVelocityDeadband) + limits.strafeKV * vx
                    - limits.strafeKA * g.y * g.curvature * v * v;
            double forward = limits.forwardKS * ramp(vy, limits.frictionVelocityDeadband) + limits.forwardKV * vy
                    + limits.forwardKA * g.x * g.curvature * v * v;
            double turn = limits.headingKS * ramp(omega, limits.frictionOmegaDeadband) + limits.headingKV * omega
                    + limits.headingKA * g.headingSecondRate * v * v;
            //...and how much each one changes per cm/s^2 of tangential acceleration
            double strafeSlope = limits.strafeKA * g.x, forwardSlope = limits.forwardKA * g.y,
                    turnSlope = limits.headingKA * g.headingRate;
            double low = -limits.maxDeceleration, high = limits.maxAcceleration;
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sh = -1; sh <= 1; sh += 2) {
                    double wheel = forward + sx * strafe + sh * turn;
                    double slope = forwardSlope + sx * strafeSlope + sh * turnSlope;
                    if (Math.abs(slope) < 1e-12) {
                        if (Math.abs(wheel) > limits.powerBudget + 1e-9) return null;
                    } else {
                        double p = (-limits.powerBudget - wheel) / slope, q = (limits.powerBudget - wheel) / slope;
                        low = Math.max(low, Math.min(p, q));
                        high = Math.min(high, Math.max(p, q));
                    }
                }
            return low > high ? null : new double[]{low, high};
        }

        /** Whether driving through this point at speed v with tangential acceleration a is within every limit. */
        private static boolean fits(Limits limits, Sample g, double v, double a) {
            if (Math.abs(g.curvature) * v * v > limits.maxLateralAcceleration + 1e-9) return false;
            double[] range = accelRange(limits, g, v);
            return range != null && a >= range[0] - 1e-9 && a <= range[1] + 1e-9;
        }

        /**
         * The fastest steady speed through an interval. It is the FIRST speed that stops fitting, found
         * by walking up from standstill: every lower speed has to be passed through to reach a higher
         * one, so a speed that fits again above a gap is not reachable. The budget has to cover the
         * static friction of every axis the path really moves; below that the path is refused.
         */
        private static double cruiseCap(Limits limits, Sample[] interval) {
            double ceiling = 2 * limits.powerBudget / Math.min(limits.forwardKV, limits.strafeKV);
            for (Sample g : interval) {
                double friction = (Math.abs(g.x) > 1e-8 ? limits.strafeKS : 0) + (Math.abs(g.y) > 1e-8 ? limits.forwardKS : 0)
                        + (Math.abs(g.headingRate) > 1e-8 ? limits.headingKS : 0);
                if (!(limits.powerBudget > friction))
                    throw new IllegalArgumentException("Power budget is below modeled friction; recalibrate or raise the budget");
                if (Math.abs(g.curvature) > 1e-12)
                    ceiling = Math.min(ceiling, Math.sqrt(limits.maxLateralAcceleration / Math.abs(g.curvature)));
            }
            int steps = 64;
            double fitting = 0;
            for (int i = 1; i <= steps; i++) {
                double v = ceiling * i / steps;
                if (!allFit(limits, interval, v)) {
                    double failing = v;
                    for (int k = 0; k < 40; k++) {
                        double mid = (fitting + failing) / 2;
                        if (allFit(limits, interval, mid)) fitting = mid; else failing = mid;
                    }
                    break;
                }
                fitting = v;
            }
            if (!Double.isFinite(fitting) || fitting <= 0) throw new IllegalArgumentException("Invalid drive model or grip limit");
            return fitting;
        }

        private static boolean allFit(Limits limits, Sample[] interval, double v) {
            for (Sample g : interval) if (!fits(limits, g, v, 0)) return false;
            return true;
        }

        /**
         * The smallest uniform slowdown of time that brings this smoothed state inside every limit,
         * or infinity if none does; smooth() then rejects the profile.
         */
        private double fitScale(Sample g, double v, double a) {
            if (fits(limits, g, v, a)) return 1;
            double low = 1, high = 1.05;
            while (!fits(limits, g, v / high, a / (high * high))) {
                low = high;
                high *= 1.05;
                if (high > 1e3) return Double.POSITIVE_INFINITY;
            }
            for (int i = 0; i < 30; i++) {
                double mid = (low + high) / 2;
                if (fits(limits, g, v / mid, a / (mid * mid))) high = mid; else low = mid;
            }
            return high;
        }

        // Shared spatial derivatives keep the planner and follower's heading feedforward consistent.
        public static double headingRate(Spline trajectory, double s, double ds) {
            double s0 = Math.max(0, s - ds), s1 = Math.min(trajectory.getLength(), s + ds);
            if (s1 - s0 <= 1e-9) return 0;
            double delta = trajectory.heading(trajectory.getTAtLength(s1)) - trajectory.heading(trajectory.getTAtLength(s0));
            return org.firstinspires.ftc.teamcode.core.Util.Math.Vector.wrapAngle(delta) / (s1 - s0);
        }

        public static double headingSecondRate(Spline trajectory, double s, double ds) {
            double s0 = Math.max(0, s - ds), s1 = Math.min(trajectory.getLength(), s + ds);
            if (s1 - s0 <= 1e-9) return 0;
            return (headingRate(trajectory, s1, ds) - headingRate(trajectory, s0, ds)) / (s1 - s0);
        }

        public State get(double timeSeconds) {
            if (smoothWindow > 0) {
                if (timeSeconds <= 0) return new State(0, 0, 0, false);
                if (timeSeconds >= duration) return new State(length, 0, 0, true);
                State s = smoothState(timeSeconds / timeScale);
                return new State(s.position, s.velocity / timeScale, s.acceleration / (timeScale * timeScale), false);
            }
            return rawState(timeSeconds);
        }

        private State rawState(double timeSeconds) {
            double time = Math.max(0, timeSeconds);
            if (length <= 1e-6 || duration <= 0) return new State(0, 0, 0, true);
            //past the end the demand is the speed the path was planned to LEAVE at, not zero: on a chained
            //path the handover happens a cycle later, and a feedforward that drops to nothing in between
            //would put a visible dent in the robot's speed at every joint
            if (time >= times[times.length - 1]) return new State(length, finalVelocity, 0, true);

            int low = 0;
            int high = times.length - 1;
            while (low < high - 1) {
                int mid = (low + high) / 2;
                if (times[mid] <= time) low = mid;
                else high = mid;
            }

            double ds = distances[low + 1] - distances[low];
            double v0 = velocities[low];
            double v1 = velocities[low + 1];
            double acceleration = ds <= 1e-9 ? 0 : (v1 * v1 - v0 * v0) / (2.0 * ds);
            double dt = time - times[low];
            double velocity = Math.max(0, v0 + acceleration * dt);
            double position = distances[low] + v0 * dt + 0.5 * acceleration * dt * dt;
            return new State(Math.min(length, Math.max(0, position)), velocity, acceleration, false);
        }

        public double getDuration() {
            return duration;
        }

        public double getPeakVelocity() {
            return peakVelocity;
        }

        /**
         * Physical limits of the robot, all measured by the tuning opmodes.
         */
        public static class Limits {
            public final double powerBudget, forwardKS, forwardKV, forwardKA, strafeKS, strafeKV, strafeKA, headingKS, headingKV, headingKA;
            public final double maxAcceleration, maxDeceleration, maxLateralAcceleration;
            public final int samples;
            //The speeds over which the follower fades kS in. The planner must fade it in identically:
            //with signed braking, a LARGER friction term can cancel more braking power, so a different
            //friction model is not a conservative substitute, it is simply a different prediction
            public final double frictionVelocityDeadband, frictionOmegaDeadband;

            public Limits(double powerBudget,
                          double forwardKS, double forwardKV, double forwardKA,
                          double strafeKS, double strafeKV, double strafeKA,
                          double headingKS, double headingKV, double headingKA,
                          double maxAcceleration, double maxDeceleration, double maxLateralAcceleration,
                          int samples, double frictionVelocityDeadband, double frictionOmegaDeadband) {
                double[] parameters = {powerBudget, forwardKS, forwardKV, forwardKA, strafeKS, strafeKV,
                        strafeKA, headingKS, headingKV, headingKA, maxAcceleration, maxDeceleration, maxLateralAcceleration,
                        frictionVelocityDeadband, frictionOmegaDeadband};
                for (double parameter : parameters)
                    if (!Double.isFinite(parameter) || parameter < 0) throw new IllegalArgumentException("Drive limits must be finite and nonnegative");
                if (powerBudget <= 0 || forwardKV <= 0 || strafeKV <= 0 || forwardKA <= 0 || strafeKA <= 0
                        || headingKA <= 0 || maxAcceleration <= 0 || maxDeceleration <= 0 || maxLateralAcceleration <= 0)
                    throw new IllegalArgumentException("A calibrated model and positive motion limits are required");
                this.powerBudget = powerBudget;
                this.forwardKS = forwardKS;
                this.forwardKV = forwardKV;
                this.forwardKA = forwardKA;
                this.strafeKS = strafeKS;
                this.strafeKV = strafeKV;
                this.strafeKA = strafeKA;
                this.headingKS = headingKS;
                this.headingKV = headingKV;
                this.headingKA = headingKA;
                this.maxAcceleration = maxAcceleration;
                this.maxDeceleration = maxDeceleration;
                this.maxLateralAcceleration = maxLateralAcceleration;
                this.samples = samples;
                this.frictionVelocityDeadband = frictionVelocityDeadband;
                this.frictionOmegaDeadband = frictionOmegaDeadband;
            }
        }

        public static class State {
            public final double position;
            public final double velocity;
            public final double acceleration;
            public final boolean done;

            public State(double position, double velocity, double acceleration, boolean done) {
                this.position = position;
                this.velocity = velocity;
                this.acceleration = acceleration;
                this.done = done;
            }
        }
    }

    // ProfileClock
    /** A smoothly retimed profile. Acceleration includes v_profile * d(rate)/dt. */
    private static final class ProfileClock {
        private final PathMotionProfile profile;
        private double time = 0;
        private double rate = 1;
        private double rateSlope;
        private int limitMisses = 0;

        public ProfileClock(PathMotionProfile profile) { this.profile = profile; }

        public Step advance(double targetRate, double dt, double riseRate, double dropRate) {
            return advance(targetRate, dt, riseRate, dropRate, 0);
        }

        /** Critically damped rate response; feasibility takes precedence over smoothing when constrained. */
        public Step advance(double targetRate, double dt, double riseRate, double dropRate, double responseSeconds) {
            if (!Double.isFinite(dt) || dt <= 0) throw new IllegalArgumentException("dt must be positive");
            targetRate = Math.max(0, Math.min(1, targetRate));
            double requestedRate = targetRate, nextSlope = 0;
            if (responseSeconds > 0) {
                double omega = 2 / responseSeconds, error = rate - targetRate;
                double temp = (rateSlope + omega * error) * dt, decay = Math.exp(-omega * dt);
                requestedRate = Math.max(0, Math.min(1, targetRate + (error + temp) * decay));
                nextSlope = (rateSlope - omega * temp) * decay;
            }
            double change = requestedRate - rate;
            double slew = Math.abs(change < 0 ? dropRate : riseRate) * dt;
            double requested = rate + Math.max(-slew, Math.min(slew, change));
            boolean constrained = Math.abs(requested - requestedRate) > 1e-12;
            Step step = preview(requested, dt);
            if (!feasible(step)) {
                constrained = true;
                // A search between two rates is only valid once one end is KNOWN to fit, so holding
                // the rate is checked rather than assumed: with signed braking, a slower motion does
                // not always fit where a faster one did.
                Step hold = preview(rate, dt);
                if (feasible(hold)) {
                    // Move as far toward the request as stays inside the limits. low only ever takes
                    // values that were checked, so the step returned is always a verified one.
                    // 24 subdivisions resolve <6e-8 of the requested rate change.
                    double low = 0, high = 1;
                    for (int i = 0; i < 24; i++) {
                        double fraction = (low + high) / 2;
                        if (feasible(preview(rate + fraction * (requested - rate), dt))) low = fraction;
                        else high = fraction;
                    }
                    step = low == 0 ? hold : preview(rate + low * (requested - rate), dt);
                } else {
                    step = recover(requested, hold, dt, riseRate, dropRate);
                }
            }
            rateSlope = constrained || responseSeconds <= 0 ? step.rateDerivative : nextSlope;
            time = step.time;
            rate = step.rate;
            return step;
        }

        private Step preview(double nextRate, double dt) {
            double nextTime = time + 0.5 * (rate + nextRate) * dt;
            PathMotionProfile.State state = profile.get(nextTime);
            double rateDerivative = (nextRate - rate) / dt;
            return new Step(nextTime, nextRate, rateDerivative, state,
                    state.velocity * nextRate,
                    state.acceleration * nextRate * nextRate + state.velocity * rateDerivative);
        }

        /**
         * Neither the requested rate nor holding the current one fits this tick. Every rate the slew
         * limits allow is tried, and the one that fits closest to the request is used. If none fits, the
         * tick is counted in limitMisses and the rate is held, the smallest change to the reference;
         * the wheel allocator then scales the feedforward down to what the wheels can deliver.
         */
        private Step recover(double requested, Step hold, double dt, double riseRate, double dropRate) {
            double lowest = Math.max(0, rate - Math.abs(dropRate) * dt);
            double highest = Math.min(1, rate + Math.abs(riseRate) * dt);
            Step best = null;
            double bestDistance = Double.POSITIVE_INFINITY;
            for (int i = 0; i <= 32; i++) {
                double candidate = lowest + (highest - lowest) * i / 32;
                double distance = Math.abs(candidate - requested);
                if (distance >= bestDistance) continue;
                Step trial = preview(candidate, dt);
                if (feasible(trial)) {
                    best = trial;
                    bestDistance = distance;
                }
            }
            if (best != null) return best;
            limitMisses++;
            return hold;
        }

        /** How many ticks no allowed rate fitted the limits, so the reference could not be kept feasible. */
        public int limitMisses() {
            return limitMisses;
        }

        private boolean feasible(Step step) {
            return profile.fitsAt(step.state.position, step.velocity, step.acceleration);
        }

        public static final class Step {
            public final double time, rate, rateDerivative, velocity, acceleration;
            public final PathMotionProfile.State state;
            private Step(double time, double rate, double rateDerivative, PathMotionProfile.State state,
                         double velocity, double acceleration) {
                this.time = time;
                this.rate = rate;
                this.rateDerivative = rateDerivative;
                this.state = state;
                this.velocity = velocity;
                this.acceleration = acceleration;
            }
        }
    }

    // LocalPathProjection
    /** Nearest point in a local arc-length window, so a closed loop cannot jump to its end. */
    private static final class LocalPathProjection {
        private final Spline path;
        private double distance;

        public LocalPathProjection(Spline path) { this.path = path; }

        public double update(Vector position, double radius, double maximumDistance) {
            double lo = Math.max(0, distance - radius);
            double hi = Math.min(Math.min(path.getLength(), maximumDistance), distance + radius);
            lo = Math.min(lo, hi);
            int samples = Math.max(1, (int) Math.ceil((hi - lo) / 2));
            double spacing = (hi - lo) / samples;
            double best = lo, cost = squaredError(lo, position);
            for (int i = 1; i <= samples; i++) {
                double s = lo + i * spacing, candidate = squaredError(s, position);
                if (candidate < cost) { best = s; cost = candidate; }
            }
            double left = Math.max(lo, best - spacing), right = Math.min(hi, best + spacing);
            // Golden-section refinement reuses one evaluation per iteration. Sub-0.005cm arc
            // precision is ample relative to odometry; avoid dozens of redundant spline evaluations.
            final double ratio = .6180339887498949;
            double a = right - ratio * (right - left), b = left + ratio * (right - left);
            double costA = squaredError(a, position), costB = squaredError(b, position);
            for (int i = 0; i < 20 && right - left > .005; i++) {
                if (costA < costB) {
                    right = b; b = a; costB = costA;
                    a = right - ratio * (right - left); costA = squaredError(a, position);
                } else {
                    left = a; a = b; costA = costB;
                    b = left + ratio * (right - left); costB = squaredError(b, position);
                }
            }
            double refined = (left + right) / 2;
            // Include exact endpoints; otherwise even a robot at the start creeps forward numerically.
            distance = squaredError(refined, position) < cost ? refined : best;
            return distance;
        }

        private double squaredError(double s, Vector position) {
            Vector error = path.calculate(path.getTAtLength(s)).subtract(position);
            return Vector.dot(error, error);
        }
    }

    // FollowerResponse
    /** Continuous response shaping, separate from measured motor-model coefficients. */
    private static final class FollowerResponse {
        private FollowerResponse() { }

        public static double demand(double value, double start, double end) {
            double x = Math.max(0, Math.min(1, (value - start) / Math.max(end - start, 1e-6)));
            return x * x * (3 - 2 * x);
        }

        public static double smooth(double previous, double target, double dt, double seconds) {
            return seconds <= 0 ? target : previous + (-Math.expm1(-dt / seconds)) * (target - previous);
        }
    }

    // MecanumPowerAllocator
    /** Reserves the wheel power needed for feedback before adding motion feedforward. */
    public static final class MecanumPowerAllocator {
        private MecanumPowerAllocator() { }

        public static double wheelDemand(Vector power) {
            return Math.abs(power.getX()) + Math.abs(power.getY()) + Math.abs(power.getHeading());
        }

        public static Result allocate(Vector correction, Vector feedforward, double headingLimit) {
            headingLimit = Math.max(1e-9, Math.min(1, headingLimit));
            double correctionScale = 1 / Math.max(1, Math.max(wheelDemand(correction),
                    Math.abs(correction.getHeading()) / headingLimit));
            Vector reserved = correction.scalarMultiply(correctionScale);
            double scale = 1;
            // These are the four wheel commands used by MecanumChassis.
            for (int xSign = -1; xSign <= 1; xSign += 2) {
                for (int hSign = -1; hSign <= 1; hSign += 2) {
                    double c = reserved.getY() + xSign * reserved.getX() + hSign * reserved.getHeading();
                    double f = feedforward.getY() + xSign * feedforward.getX() + hSign * feedforward.getHeading();
                    scale = Math.min(scale, availableScale(c, f, 1));
                }
            }
            scale = Math.max(0, Math.min(scale, availableScale(reserved.getHeading(), feedforward.getHeading(), headingLimit)));
            Vector power = reserved.add(feedforward.scalarMultiply(scale));
            return new Result(power, scale, correctionScale, wheelDemand(correction.add(feedforward)));
        }

        /** Preserve nominal motion for small errors; continuously give recovery corrections priority. */
        public static Result allocate(Vector correction, Vector feedforward, double headingLimit, double recovery) {
            recovery = Math.max(0, Math.min(1, recovery));
            Result first = allocate(correction.scalarMultiply(recovery), feedforward, headingLimit);
            double reservedCorrection = recovery * first.correctionScale;
            Result remainder = allocate(first.power, correction.scalarMultiply(1 - reservedCorrection), headingLimit);
            return new Result(remainder.power, first.feedforwardScale,
                    reservedCorrection + (1 - reservedCorrection) * remainder.feedforwardScale,
                    wheelDemand(correction.add(feedforward)));
        }

        private static double availableScale(double reserved, double added, double limit) {
            if (Math.abs(added) < 1e-12) return 1;
            return ((added > 0 ? limit : -limit) - reserved) / added;
        }

        public static final class Result {
            public final Vector power;
            public final double feedforwardScale, correctionScale, requestedWheelDemand;
            private Result(Vector power, double feedforwardScale, double correctionScale, double requestedWheelDemand) {
                this.power = power;
                this.feedforwardScale = feedforwardScale;
                this.correctionScale = correctionScale;
                this.requestedWheelDemand = requestedWheelDemand;
            }
        }
    }
}
