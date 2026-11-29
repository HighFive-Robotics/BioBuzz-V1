package org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Follower;

import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.FollowerConstants.tPIDCoeff_SplineFollower;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.hPIDCoeff_GoToPoint;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.hPIDCoeff_finalAdj;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.holdFinalPoint;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.shouldUsePhysicalBraking;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.tPIDCoeff_GoToPoint;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.tPIDCoeff_finalAdj;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.useFinalAdj;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.GoToPointConstants.velocityThreshold;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.LQRSplineConstants.angularVelocityTolerance;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.Forward;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.Heading;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.Lateral;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.forwardMultiplier;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.headingMultiplier;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.lateralMultiplier;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.MecanumChassisConstants.resetMultipliers;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.WAIT_TIME_VARIABLE;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.disableWarningErrors;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.robotLengthInCMs;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.robotWidthInCMs;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Constants.useDashboard;
import static org.firstinspires.ftc.teamcode.core.Util.utils.Globals.isAuto;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Chassis.MecanumChassis;
import org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Localizer.Localizer;
import org.firstinspires.ftc.teamcode.core.Modules.DriveModule.Localizer.PinPointLocalizer;
import org.firstinspires.ftc.teamcode.core.Modules.Module;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SplineGenerator.SplineChain;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SplineGenerator.Spline;
import org.firstinspires.ftc.teamcode.core.Util.Algorithm.SquidController;
import org.firstinspires.ftc.teamcode.core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.core.Util.Math.Vector;
import org.firstinspires.ftc.teamcode.core.Util.utils.DashboardPoseTracker;
import org.firstinspires.ftc.teamcode.core.Util.utils.DrawRobot;
import org.firstinspires.ftc.teamcode.core.Util.utils.Globals;

import org.firstinspires.ftc.teamcode.core.Util.Algorithm.ContinuousStallDetector;
import org.firstinspires.ftc.teamcode.core.Util.utils.Constants;
import java.util.LinkedList;
import java.util.Queue;
import java.util.concurrent.TimeUnit;

public class SpeediDrive implements Module, AutoCloseable {
    //The drivetrain BRAKES at zero power. Every deceleration constant, and the glide predictor built on
    //them, is measured with it braking, so it has to drive that way too: a robot that coasts where it
    //was measured braking rolls much further than anything predicts and lands long.
    //GoToPointConstants.shouldUsePhysicalBraking answers a DIFFERENT question - whether go-to-point aims
    //at the predicted stop point instead of PID-ing its way down to the target - and does not decide
    //what zero power does; both constructors below therefore use this one value
    private static final boolean BRAKE_AT_ZERO_POWER = true;
    //cm/s: a measured speed this small is encoder noise, not motion along the path
    private static final double ENTRY_SPEED_NOISE = 1;
    private final SquidController tPid = new SquidController(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
    private final PIDController hPid = new PIDController(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d);
    public PinPointLocalizer localizer;
    public MecanumChassis motors;
    public boolean robotIsStuck = false;
    /**
     * Latched when the odometry keeps reporting invalid samples, or a closed-loop mode keeps producing a
     * non-finite command, for longer than SENSOR_FAULT_SECONDS (or at once when a start sees invalid
     * odometry). While latched, every closed-loop mode brakes and every closed-loop start throws until
     * clearSensorFault(); open-loop MANUAL commands (setSpeedVector) are still allowed. Stop the auto
     * when it is set.
     */
    public boolean sensorFault = false;
    // How long invalid localization may last (one bad read, a glitch) before the fault latches.
    private static final double SENSOR_FAULT_SECONDS = 0.25;
    private final ElapsedTime invalidStateTimer = new ElapsedTime();
    private boolean invalidStateActive = false;
    // The LQR follower was not run for at least one loop (invalid-odometry hold): resync its clock.
    private boolean followerSkipped = false;
    // Measures an invalid-odometry hold so the stall detector can leave it out.
    private final ElapsedTime odometryHoldTimer = new ElapsedTime();
    private boolean odometryHoldActive = false;
    public VectorialSplineFollower follower;
    public LQRSplineFollower lqrFollower;
    private double controlDt = Double.NaN;
    private final ContinuousStallDetector stallDetector = new ContinuousStallDetector();
    private boolean lqrEndgame;
    private boolean lqrAcquiring;
    private Pose lqrEntryPose;
    private static final double ENTRY_POSITION_TOLERANCE_CM = 3;
    private static final double ENTRY_HEADING_TOLERANCE_DEGREES = 3;
    private final ElapsedTime endgameTimer = new ElapsedTime();
    private Vector endgameEntryPower = new Vector(0, 0, 0);
    private long nextDashboardNanos;
    // Opt-in instrumentation. The normal autonomous loop does not take these timestamps.
    public boolean measureUpdateCosts = false;
    public double lastLocalizationSeconds, lastFollowerSeconds, lastDashboardSeconds;
    public Spline curve = null;
    public DashboardPoseTracker poseTracker;
    Telemetry telemetry;
    HardwareMap hardwareMap;
    Vector powerVector;
    boolean trajectoryDone = true;
    ElapsedTime timer = new ElapsedTime();
    Queue<Pose> targetPositions = new LinkedList<>();
    boolean isOnlyTarget = false;
    ElapsedTime timerSinceStart = new ElapsedTime();
    double startAngleTraj = 0;
    RunMode runMode = RunMode.MANUAL;
    boolean customTolerance = false;
    Pose tolerance = new Pose(), lastTolerance = new Pose(WAIT_TIME_VARIABLE, WAIT_TIME_VARIABLE, DistanceUnit.CM, WAIT_TIME_VARIABLE, AngleUnit.RADIANS);
    double smoothingDist = 0;
    double initialDistance = 0;
    boolean shouldWaitToStop = false, lastShouldWaitToStop = false;
    public boolean noGoZone = false, willEnterNoGoZone = false, goingToNewTargetForAvoidingNoGoZone = false;
    public Pose topLeftCorner = new Pose(), topRightCorner = new Pose(), bottomLeftCorner = new Pose(), bottomRightCorner = new Pose();
    private Pose lastTarget = new Pose();
    private Pose targetPose = new Pose(), falseTargetPose = new Pose();
    private Vector speedVector = new Vector(0, 0, 0);
    private int n;
    // Plans BezierSplines built after this drive; ready, valid profiles avoid planning at handover
    private BackgroundPathPlanner pathPlanner;


    public SpeediDrive(HardwareMap hardwareMap, Pose startPose, Telemetry telemetry, boolean isAuto) {
        Globals.isAuto = isAuto;
        motors = new MecanumChassis(hardwareMap, BRAKE_AT_ZERO_POWER);
        localizer = new PinPointLocalizer(hardwareMap, startPose, telemetry);

        if (useDashboard) poseTracker = new DashboardPoseTracker(localizer);
        timer.reset();
        timerSinceStart.reset();
        this.telemetry = telemetry;
        this.hardwareMap = hardwareMap;
        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();
        startBackgroundPlanning();
    }

    public SpeediDrive(HardwareMap hardwareMap, Telemetry telemetry, boolean isAuto) {
        Globals.isAuto = isAuto;
        motors = new MecanumChassis(hardwareMap, BRAKE_AT_ZERO_POWER);
        localizer = new PinPointLocalizer(hardwareMap, new Pose(), telemetry);

        if (useDashboard) poseTracker = new DashboardPoseTracker(localizer);
        timer.reset();
        timerSinceStart.reset();
        this.telemetry = telemetry;
        this.hardwareMap = hardwareMap;
        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();
        startBackgroundPlanning();
    }

    public SpeediDrive(HardwareMap hardwareMap, Pose startPose, Telemetry telemetry, boolean brake, boolean isAuto) {
        this(hardwareMap, new PinPointLocalizer(hardwareMap, startPose, telemetry), telemetry, brake, isAuto);
    }

    /**
     * Uses a localizer built by the caller. For TeleOp after the autonomous, pass
     * {@code new PinPointLocalizer(hardwareMap, telemetry)} so the Pinpoint is not reset and the drive
     * continues from the pose where the autonomous ended.
     */
    public SpeediDrive(HardwareMap hardwareMap, PinPointLocalizer localizer, Telemetry telemetry, boolean isAuto) {
        this(hardwareMap, localizer, telemetry, BRAKE_AT_ZERO_POWER, isAuto);
    }

    public SpeediDrive(HardwareMap hardwareMap, PinPointLocalizer localizer, Telemetry telemetry, boolean brake, boolean isAuto) {
        Globals.isAuto = isAuto;
        motors = new MecanumChassis(hardwareMap, brake);
        this.localizer = localizer;
        if (useDashboard) poseTracker = new DashboardPoseTracker(localizer);
        timer.reset();
        timerSinceStart.reset();
        this.telemetry = telemetry;
        this.hardwareMap = hardwareMap;
        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();
        startBackgroundPlanning();
    }

    /**
     * Build paths during INIT to give the worker time to finish before their start. The OpMode STOP
     * notification or close() releases the planner; a newer drive also shuts down the previous one.
     */
    private void startBackgroundPlanning() {
        pathPlanner = new BackgroundPathPlanner(telemetry);
        pathPlanner.registerLifecycle();
        BezierSpline.CreationListener previous = BezierSpline.setCreationListener(pathPlanner);
        if (previous instanceof BackgroundPathPlanner) ((BackgroundPathPlanner) previous).shutdown();
    }

    /** End-of-OpMode cleanup. Ordinary stop() leaves planning available for later paths. */
    @Override
    public void close() {
        pathPlanner.shutdown();
        stop();
    }

    public RunMode getRunMode() {
        return runMode;
    }

    public void setRunMode(RunMode runMode) {
        this.runMode = runMode;
    }

    public void setSpline_withInstantHeadingChange(Spline trajectory) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.runMode = RunMode.Spline;
        this.curve = trajectory;
        localizer.update();
        trajectory.setFirstHeading(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));
        if (trajectory.getTargetAngle() == Double.POSITIVE_INFINITY)
            trajectory.setTargetHeading(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));
        follower = new VectorialSplineFollower(localizer.getPoseEstimate(), trajectory, telemetry);
        targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
        falseTargetPose = targetPose;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        trajectoryDone = false;
        robotIsStuck = false;
        timerSinceStart.reset();
        stallDetector.reset();
    }

    /**
     * Sets a spline that should be followed with a slower heading change
     *
     * @param trajectory   the trajectory to follow
     * @param rateOfChange variable between 0 and 1 that determines the rate of change of the heading(look into linear interpolation for further details)
     */
    public void setSpline_withSlowerHeadingChange(Spline trajectory, double rateOfChange) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.runMode = RunMode.Spline;
        this.curve = trajectory;
        localizer.update();
        trajectory.setFirstHeading(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));
        if (trajectory.getTargetAngle() == Double.POSITIVE_INFINITY)
            trajectory.setTargetHeading(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));
        follower = new VectorialSplineFollower(localizer.getPoseEstimate(), trajectory, telemetry, Range.clip(rateOfChange, 0, 1));
        targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
        falseTargetPose = targetPose;
        robotIsStuck = false;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        trajectoryDone = false;
        timerSinceStart.reset();
        stallDetector.reset();
    }

    public void setSpline_withTangentialHeadingChange(Spline trajectory) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.runMode = RunMode.Spline;
        this.curve = trajectory;
        localizer.update();
        trajectory.setFirstHeading(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));
        follower = new VectorialSplineFollower(localizer.getPoseEstimate(), trajectory, telemetry);
        targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
        falseTargetPose = targetPose;
        robotIsStuck = false;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        trajectoryDone = false;
        timerSinceStart.reset();
        stallDetector.reset();
    }

    public void setSpline_withTangentialHeadingChange(Spline trajectory, double startAngleOfTrajInDegrees) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.runMode = RunMode.Spline;
        this.curve = trajectory;
        localizer.update();
        trajectory.setFirstHeading(Math.toRadians(startAngleOfTrajInDegrees));
        follower = new VectorialSplineFollower(localizer.getPoseEstimate(), trajectory, telemetry);
        targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
        falseTargetPose = targetPose;
        robotIsStuck = false;
        startAngleTraj = Math.toRadians(startAngleOfTrajInDegrees);
        trajectoryDone = false;
        timerSinceStart.reset();
        stallDetector.reset();
    }

    // Rebuild interpolated paths from measured heading only when the planned start differs materially.
    private static final double INTERPOLATION_START_TOLERANCE = Math.toRadians(3);

    /**
     * Settled enough to start a path planned from rest: the same speed limits isFinished() uses to
     * call the previous path done, so a normal FSM handover always counts as a start from rest.
     */
    private boolean isAtRest() {
        Vector velocity = localizer.getVelocity();
        double speedLimit = Constants.LQRSplineConstants.useGoToPointEndgame
                ? velocityThreshold : Constants.LQRSplineConstants.velocityTolerance;
        return velocity.getMagnitude() <= speedLimit
                && Math.abs(Math.toDegrees(velocity.getHeading())) <= angularVelocityTolerance;
    }

    /** how fast the robot is already travelling along the start of a path, cm/s (never negative) */
    private double entrySpeedAlong(Spline trajectory) {
        if (isAtRest()) return 0;
        Vector tangent = Vector.polar(1, trajectory.firstDerivative(0).getRelativeHeading());
        double speed = Vector.dot(localizer.getVelocity(), tangent);
        // Never refuse a start mid-auto. Sideways drift, reversing or rotation that does not match the
        // path are tracking errors the follower corrects; only the speed along the path is carried in.
        //a standing robot still measures a few tenths of a cm/s, and reporting that as an entry speed
        //makes the planner treat a path started from rest as a moving handover: below this it IS rest
        if (!Double.isFinite(speed)) requireValidLocalization(); // throws: invalid data is a fault, not rest
        return speed > ENTRY_SPEED_NOISE ? speed : 0;
    }

    /** Runs any declared heading type, or a SplineChain with each part's declared heading. */
    public void setSpline_withLQR(Spline trajectory) {
        try {
            localizer.update();
            if (trajectory instanceof BezierSpline) {
                BezierSpline spline = (BezierSpline) trajectory;
                if (spline.hasHeadingInterpolation()) {
                    double current = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
                    if (Math.abs(Vector.wrapAngle(spline.getInterpolationStart() - current))
                            > INTERPOLATION_START_TOLERANCE) {
                        // The planned start heading is stale. Keep the requested turn window and end
                        // heading, but build a new profile from the robot's measured heading.
                        spline.setHeadingInterpolation(current, spline.getInterpolationEnd(),
                                spline.getTurnFrom(), spline.getTurnTo());
                    }
                }
            }
            // A rest-to-rest start uses the plan made in the background when the spline was built
            if (isAtRest()) {
                BackgroundPathPlanner.Prepared ready = pathPlanner.take(trajectory,
                        BackgroundPathPlanner.modeOf(trajectory));
                if (ready != null) {
                    activatePrepared(ready.trajectory, ready.follower);
                    return;
                }
            }
            startPreparedLQR(trajectory, 0);
        } catch (RuntimeException failure) {
            stop();
            throw failure;
        }
    }

    private static boolean isFinite(Vector v) {
        return v != null && Double.isFinite(v.getX()) && Double.isFinite(v.getY()) && Double.isFinite(v.getHeading());
    }

    private static boolean isFinite(Pose p) {
        return p != null && Double.isFinite(p.getX(DistanceUnit.CM)) && Double.isFinite(p.getY(DistanceUnit.CM))
                && Double.isFinite(p.getHeading(AngleUnit.RADIANS));
    }

    /**
     * The latest odometry sample itself was valid (the localizer's public estimates fall back to the
     * last good values, so finiteness alone cannot tell) and every estimate the drive uses is finite.
     */
    private boolean localizationIsFinite() {
        return localizer.isSampleValid()
                && isFinite(localizer.getPoseEstimate()) && isFinite(localizer.getPredictedPoseEstimate())
                && isFinite(localizer.getVelocity());
    }

    /**
     * The only way a closed-loop mode drives the motors. A non-finite command brakes and counts toward
     * the fault timeout; only a valid command sent on valid data ends an invalid episode.
     */
    private void sendCommand(Vector command, boolean smooth) {
        if (!isFinite(command)) {
            holdForInvalidState();
            return;
        }
        invalidStateActive = false;
        powerVector = command;
        if (smooth) motors.setMotorPowerSmooth(command);
        else motors.setMotorPower(command);
    }

    private void brakeForLatchedFault() {
        motors.setMotorPower(0, 0, 0, 0);
        powerVector = new Vector(0, 0, 0);
    }

    /**
     * Runs in update() before any completion, waypoint or stall decision. While a closed loop is active,
     * an invalid sample brakes and skips all of that bookkeeping: stale estimates must neither finish a
     * path (an FSM would advance during the grace period) nor count as the robot being stuck.
     */
    private boolean holdIfOdometryInvalid() {
        if ((trajectoryDone && !holdFinalPoint) || (!sensorFault && localizationIsFinite())) {
            // Valid again: the held interval had no trustworthy motion data, so the stall clock skips it.
            if (odometryHoldActive) stallDetector.excludeInterval(odometryHoldTimer.seconds());
            odometryHoldActive = false;
            return false;
        }
        if (!odometryHoldActive) {
            odometryHoldActive = true;
            odometryHoldTimer.reset();
        }
        if (sensorFault) brakeForLatchedFault();
        else holdForInvalidState();
        followerSkipped = true;
        return true;
    }

    /** Zero power now; latch sensorFault if the invalid data lasts longer than a glitch. */
    private void holdForInvalidState() {
        motors.setMotorPower(0, 0, 0, 0);
        powerVector = new Vector(0, 0, 0);
        if (!invalidStateActive) {
            invalidStateActive = true;
            invalidStateTimer.reset();
        }
        if (invalidStateTimer.seconds() >= SENSOR_FAULT_SECONDS) {
            sensorFault = true;
            stop();
        }
    }

    /**
     * A path is never planned or started from an invalid pose or velocity, nor after a latched fault:
     * isDone() reports true once the fault latches, so an FSM must not silently skip on to later paths.
     */
    private void requireValidLocalization() {
        if (sensorFault)
            throw new IllegalStateException("Localization fault latched: check the odometry, then clearSensorFault() to drive again");
        if (localizationIsFinite()) {
            odometryHoldActive = false; // a new start resets its own stall detector
            return;
        }
        sensorFault = true;
        throw new IllegalStateException("Localizer reports a non-finite pose or velocity: not starting the path");
    }

    /**
     * Re-arm after the cause of a sensorFault has been dealt with (e.g. after resetPosition()). Reads a
     * fresh odometry sample first and clears the latch only if that sample is valid (finite and READY),
     * so a stale, still-resetting or still-faulty device is never accepted. Call it again later if it
     * returns false.
     *
     * @return true when the fault is cleared and closed-loop starts are allowed again
     */
    public boolean clearSensorFault() {
        localizer.update();
        if (!localizationIsFinite()) return false;
        sensorFault = false;
        invalidStateActive = false;
        odometryHoldActive = false;
        return true;
    }

    private void startPreparedLQR(Spline trajectory, double endVelocity) {
        requireValidLocalization();
        // Build/validate before replacing the active follower. No planning takes place at a join.
        activateLQR(trajectory, new LQRSplineFollower(trajectory, telemetry, entrySpeedAlong(trajectory), endVelocity));
    }

    /**
     * An independent path snapshot planned from rest during INIT. Each handle starts once. Starting
     * rechecks motion, heading, calibration and available voltage; stale profiles are replanned.
     */
    public static final class PlannedPath {
        private final Spline trajectory;
        private final LQRSplineFollower follower;
        private boolean started = false;

        private PlannedPath(Spline trajectory, LQRSplineFollower follower) {
            this.trajectory = trajectory;
            this.follower = follower;
        }
    }

    /** Prepare any declared path type (including chains) before it is needed. */
    public PlannedPath planSpline_withLQR(Spline trajectory) {
        BackgroundPathPlanner.Prepared ready = pathPlanner.take(trajectory,
                BackgroundPathPlanner.modeOf(trajectory));
        if (ready != null) return new PlannedPath(ready.trajectory, ready.follower);
        Spline copy = trajectory.copy();
        return new PlannedPath(copy, new LQRSplineFollower(copy, telemetry, 0, 0));
    }

    /** The same start interface for an explicitly prepared path handle. */
    public void setSpline_withLQR(PlannedPath path) {
        startPlanned(path);
    }

    /** Starts an independent prepared path, rebuilding its profile when the start conditions changed. */
    private void startPlanned(PlannedPath path) {
        if (path.started) throw new IllegalStateException("A planned path can only be started once: plan it again");
        try {
            activatePrepared(path.trajectory, path.follower);
            path.started = true;
        } catch (RuntimeException failure) {
            stop();
            throw failure;
        }
    }

    private void activatePrepared(Spline trajectory, LQRSplineFollower prepared) {
        localizer.update();
        double current = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        // Only an interpolated turn is replanned from the measured heading. A fixed or tangential path
        // keeps its plan: the follower corrects a heading error, exactly as an unplanned start does.
        boolean headingChanged = trajectory instanceof BezierSpline
                && ((BezierSpline) trajectory).hasHeadingInterpolation()
                && Math.abs(Vector.wrapAngle(trajectory.heading(0) - current)) > INTERPOLATION_START_TOLERANCE;
        if (headingChanged) {
            trajectory = trajectory.copy(); // Keep the saved profile and its geometry paired if replanning fails.
            BezierSpline spline = (BezierSpline) trajectory;
            spline.setHeadingInterpolation(current, spline.getInterpolationEnd(),
                    spline.getTurnFrom(), spline.getTurnTo());
        }
        if (headingChanged || !isAtRest() || !prepared.planningSettings.isCurrent()) {
            startPreparedLQR(trajectory, 0);
        } else {
            activateLQR(trajectory, prepared);
        }
    }

    private void activateLQR(Spline trajectory, LQRSplineFollower prepared) {
        requireValidLocalization();
        followerSkipped = false;
        this.runMode = RunMode.LQRSpline;
        this.curve = trajectory;
        lqrFollower = prepared;
        lqrFollower.useExternalEndgame(Constants.LQRSplineConstants.useGoToPointEndgame);
        lqrEndgame = false;
        lqrEntryPose = new Pose(trajectory.calculate(0), trajectory.heading(0));
        Pose measured = localizer.getPoseEstimate();
        // A declared start is a path reference, never an odometry reset or exact-placement requirement.
        // Small offsets are normal LQR errors. Larger offsets get recovered before the clock starts.
        lqrAcquiring = measured.distanceTo(lqrEntryPose, DistanceUnit.CM)
                > Math.max(ENTRY_POSITION_TOLERANCE_CM, Constants.LQRSplineConstants.crossTrackSlowdownStart)
                || Math.abs(Math.toDegrees(Vector.wrapAngle(lqrEntryPose.getHeading(AngleUnit.RADIANS)
                - measured.getHeading(AngleUnit.RADIANS))))
                > Math.max(ENTRY_HEADING_TOLERANCE_DEGREES, Constants.LQRSplineConstants.headingSlowdownStart);
        if (lqrAcquiring) {
            tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
            hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);
            tPid.reset(); hPid.reset(); resetMultipliers();
        }
        double firstHeading = trajectory.heading(0);
        targetPose = new Pose(trajectory.calculate(1), trajectory.heading(1));
        falseTargetPose = targetPose;
        robotIsStuck = false;
        startAngleTraj = firstHeading;
        trajectoryDone = false;
        timerSinceStart.reset();
        stallDetector.reset();
    }

    public void setSpeedVector(Vector speedVector) {
        this.runMode = RunMode.MANUAL;
        this.speedVector = speedVector;
    }

    public void setTargetPose(Pose targetPose, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        robotIsStuck = false;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        timerSinceStart.reset();
        stallDetector.reset();
        motors.setMinPowersToOvercomeFriction();

        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();
        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);

        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    public void setTargetPose(Pose targetPose, Pose tolerance, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        timerSinceStart.reset();
        stallDetector.reset();
        customTolerance = true;
        robotIsStuck = false;
        this.tolerance = tolerance;

        motors.setMinPowersToOvercomeFriction();

        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();

        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    public void setTargetPose(Pose targetPose, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory, Pose topLeftCorner, Pose bottomRightCorner, double smoothingDist) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        disableNoGoZone();
        setNoGoZone(topLeftCorner, bottomRightCorner, smoothingDist);
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        robotIsStuck = false;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        timerSinceStart.reset();
        stallDetector.reset();
        motors.setMinPowersToOvercomeFriction();

        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();
        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);

        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    public void setTargetPose(Pose targetPose, Pose tolerance, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory, Pose topLeftCorner, Pose bottomRightCorner, double smoothingDist) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        disableNoGoZone();
        setNoGoZone(topLeftCorner, bottomRightCorner, smoothingDist);
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        timerSinceStart.reset();
        stallDetector.reset();
        customTolerance = true;
        robotIsStuck = false;
        this.tolerance = tolerance;

        motors.setMinPowersToOvercomeFriction();

        tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
        hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);

        tPid.reset();
        hPid.reset();

        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    public void updateTargetPose(Pose targetPose, Pose tolerance, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        customTolerance = true;
        robotIsStuck = false;
        timerSinceStart.reset();
        this.tolerance = tolerance;
        stallDetector.reset();

        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    public void updateTargetPose(Pose targetPose, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        this.shouldWaitToStop = shouldWaitToStopCompletelyAtTheEndOfTrajectory;
        this.runMode = RunMode.PID;
        this.targetPose = targetPose;
        falseTargetPose = targetPose;
        targetPositions.clear();
        trajectoryDone = false;
        isOnlyTarget = true;
        startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
        customTolerance = false;
        robotIsStuck = false;
        timerSinceStart.reset();
        stallDetector.reset();

        initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
        if (noGoZone && !goingToNewTargetForAvoidingNoGoZone) {
            if (checkIfInsideNoGoZone(localizer.getPoseEstimate(), targetPose)) {
                recalibrateTargetToAvoidNoGoZone();
            }
        }
    }

    /**
     * @param targetPositions   the list of targets that the robot will go to in order that they are given
     * @param smoothingDistance the distance used to accelerate to a target for not stopping between each one (before the final one which is always accurate)
     *                          the higher this is the more the robot will drift after switching to another target
     *                          the lower this is the slower it will switch between targets(it will stop in the corner, then continue to the next one/to the final target)
     *                                                                                                                                                                                                                                                                                                             TODO test with different smoothingDistances before sticking to one you like
     */
    public void setTargetsList(Queue<Pose> targetPositions, double smoothingDistance) {
        requireValidLocalization(); // closed loop: refuse on a latched fault or invalid odometry
        this.targetPositions.clear();
        this.smoothingDist = smoothingDistance;
        this.runMode = RunMode.PID;
        this.targetPositions = targetPositions;
        this.shouldWaitToStop = false;
        n = targetPositions.size();
        if (n > 1) {
            targetPose = targetPositions.poll();
            falseTargetPose = calculateFalseTarget(targetPose);
            startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
            trajectoryDone = false;
            isOnlyTarget = false;
            robotIsStuck = false;
            timerSinceStart.reset();
            stallDetector.reset();
            initialDistance = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
        } else setTargetPose(targetPositions.poll(), false);
    }

    private Pose calculateFalseTarget(Pose target) {
        Pose currentPose = localizer.getPoseEstimate();
        Pose difference = target.subtract(currentPose);
        double len = currentPose.distanceTo(targetPose, DistanceUnit.CM);
        if (len == 0) return target;
        // unit direction from current -> target
        double ux = difference.getX(DistanceUnit.CM) / len, uy = difference.getY(DistanceUnit.CM) / len;

        smoothingDist = Range.clip(smoothingDist, 0, Double.MAX_VALUE);
        double fx = target.getX(DistanceUnit.CM) + ux * smoothingDist;
        double fy = target.getY(DistanceUnit.CM) + uy * smoothingDist;
        return new Pose(fx, fy, DistanceUnit.CM, target.getHeading(AngleUnit.RADIANS), AngleUnit.RADIANS);
    }

    /**
     * Strafes a distance on OX and OY relative to the robot
     *
     * @param distanceInCmLateral                            the distance to drive laterally (negative to drive left and positive to drive right)
     * @param distanceInCmForward                            the distance to drive forwardly (negative to drive back and positive to drive forward)
     * @param degreesToTurn                                  the number of degrees to turn
     * @param shouldWaitToStopCompletelyAtTheEndOfTrajectory either the robot should stop completely or not at the end of the strafe
     */
    public void driveRelativelyToRobotPos(double distanceInCmLateral, double distanceInCmForward, double degreesToTurn, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        setTargetPose(getCurrentPos().add(new Pose(distanceInCmLateral, distanceInCmForward, DistanceUnit.CM, degreesToTurn, AngleUnit.DEGREES).rotateFieldCoordinate(getCurrentPos().getHeading(AngleUnit.RADIANS))), shouldWaitToStopCompletelyAtTheEndOfTrajectory);
    }

    public void driveRelativelyToRobotPos(double distanceInCmLateral, double distanceInCmForward, double degreesToTurn, Pose tolerance, boolean shouldWaitToStopCompletelyAtTheEndOfTrajectory) {
        setTargetPose(getCurrentPos().add(new Pose(distanceInCmLateral, distanceInCmForward, DistanceUnit.CM, degreesToTurn, AngleUnit.DEGREES).rotateFieldCoordinate(getCurrentPos().getHeading(AngleUnit.RADIANS))), tolerance, shouldWaitToStopCompletelyAtTheEndOfTrajectory);
    }

    public boolean stopped() {
        if (!shouldWaitToStop) return true;
        return localizer.getVelocity().getMagnitude() <= velocityThreshold;
    }

    @Override
    public void update() {
        update(Double.NaN);
    }

    /** Optional measured timestep for scheduled LQR callers; other callers retain the follower clock. */
    public void update(double measuredDt) {
        if (!Double.isNaN(measuredDt) && (!Double.isFinite(measuredDt) || measuredDt <= 0))
            throw new IllegalArgumentException("Control dt must be positive");
        controlDt = measuredDt;
        long stageStart = measureUpdateCosts ? System.nanoTime() : 0;
        if (measureUpdateCosts) { lastFollowerSeconds = 0; lastDashboardSeconds = 0; }
        if (isAuto) {
            localizer.update();
            if (measureUpdateCosts) lastLocalizationSeconds = (System.nanoTime() - stageStart) * 1e-9;
            if (runMode != RunMode.MANUAL && !robotIsStuck && !holdIfOdometryInvalid()) {
                if (runMode == RunMode.LQRSpline) {
                    if (!lqrAcquiring && lqrFollower != null && lqrFollower.isFinished(localizer.getPoseEstimate(), localizer.getVelocity())) {
                        trajectoryDone = true;
                        robotIsStuck = false;
                    }
                } else if (isOnlyTarget || runMode == RunMode.Spline) {
                    if (!customTolerance) {
                        if (reachedTarget(3) && reachedHeading(3) && stopped()) {
                            trajectoryDone = true;
                            robotIsStuck = false;
                        }
                    } else if (getXError(DistanceUnit.CM) <= tolerance.getX(DistanceUnit.CM) && getYError(DistanceUnit.CM) <= tolerance.getY(DistanceUnit.CM) && reachedHeading(tolerance.getHeading(AngleUnit.DEGREES)) && stopped()) {
                        trajectoryDone = true;
                        robotIsStuck = false;
                    }
                } else {
                    if (getPercentageOfTrajectoryDone() >= 90.0) {
                        trajectoryDone = false;
                        robotIsStuck = false;

                        do targetPose = targetPositions.poll();
                        while (targetPose == null && !targetPositions.isEmpty());

                        if (targetPose == null) {
                            trajectoryDone = true;
                            robotIsStuck = false;
                        } else {
                            falseTargetPose = calculateFalseTarget(targetPose);
                            initialDistance = targetPose != null ? targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM) : 0;
                            if (targetPositions.isEmpty() && !goingToNewTargetForAvoidingNoGoZone)
                                isOnlyTarget = true;
                        }
                    }
                }

                if (goingToNewTargetForAvoidingNoGoZone && trajectoryDone) {
                    if (!lastTolerance.equals(new Pose(WAIT_TIME_VARIABLE, WAIT_TIME_VARIABLE, DistanceUnit.CM, WAIT_TIME_VARIABLE, AngleUnit.RADIANS)))
                        updateTargetPose(lastTarget, lastTolerance, lastShouldWaitToStop);
                    else updateTargetPose(lastTarget, lastShouldWaitToStop);
                    lastTolerance = new Pose(WAIT_TIME_VARIABLE, WAIT_TIME_VARIABLE, DistanceUnit.CM, WAIT_TIME_VARIABLE, AngleUnit.RADIANS);
                    goingToNewTargetForAvoidingNoGoZone = false;
                    willEnterNoGoZone = false;
                    noGoZone = true;
                }

                if (!trajectoryDone) {
                    checkIfRobotIsStuck();
                }

                if (robotIsStuck) {
                    trajectoryDone = true;
                    motors.setMotorPower(0, 0, 0, 0);
                    powerVector = new Vector(0, 0, 0);
                } else {
                    if (!trajectoryDone || holdFinalPoint) updatePowerVector();
                    else motors.setMotorPower(0, 0, 0, 0);
                }
            }

            motors.update();
            // Diagnostics run after actuation, at 10 Hz instead of rebuilding the field every tick.
            long now = System.nanoTime();
            if (useDashboard && now >= nextDashboardNanos) {
                if (poseTracker == null) poseTracker = new DashboardPoseTracker(localizer);
                poseTracker.update();
                DrawRobot.drawDebug(this);
                nextDashboardNanos = now + 100_000_000L;
                if (measureUpdateCosts) lastDashboardSeconds = (System.nanoTime() - now) * 1e-9;
            }
        } else {
            localizer.updateOnlyImu();
            motors.update();
        }
    }

    public void updatePowerVector() {
        // MANUAL is open loop: it uses no localization, so neither the latch nor invalid data blocks it.
        if (runMode == RunMode.MANUAL) {
            motors.setMotorPowerForced(isFinite(speedVector) ? speedVector : new Vector(0, 0, 0));
            return;
        }
        // Closed-loop modes never drive on a latched fault or from invalid localization.
        if (sensorFault) {
            brakeForLatchedFault();
            followerSkipped = true;
            return;
        }
        if (!localizationIsFinite()) {
            holdForInvalidState();
            followerSkipped = true;
            return;
        }
        Pose currentPose;
        if (!shouldUsePhysicalBraking) currentPose = localizer.getPoseEstimate();
        else currentPose = localizer.getPredictedPoseEstimate();

        switch (runMode) {
            case PID:
            case CalibrateSplinePID:
                calculateGoToPointPower(currentPose);
                sendCommand(powerVector, true);
                break;
            case Spline:
                motors.resetMinPowersToOvercomeFriction();
                Vector followerPower = follower.getMotorPower(currentPose, localizer.getVelocity(), localizer.getGlideVector());
                if (followerPower.equals(new Vector(WAIT_TIME_VARIABLE, WAIT_TIME_VARIABLE))) {
                    resetMultipliers();
                    updateTargetPose(targetPose, false);
                } else {
                    Vector field = followerPower.rotate(currentPose.getHeading(AngleUnit.RADIANS));
                    sendCommand(new Vector(field.getX() * lateralMultiplier, field.getY() * forwardMultiplier,
                            field.getHeading() * headingMultiplier), false);
                }
                break;
            case LQRSpline:
                if (lqrFollower != null) {
                    if (lqrAcquiring && recoverSplineEntry(currentPose)) break;
                    if (!lqrEndgame) motors.resetMinPowersToOvercomeFriction();
                    long followerStart = measureUpdateCosts ? System.nanoTime() : 0;
                    // After a hold the reference resumes where it paused, instead of catching up by the
                    // whole braking interval ahead of a robot that was braking.
                    if (followerSkipped) {
                        lqrFollower.resynchronizeClock();
                        followerSkipped = false;
                    }
                    Vector followerPowerLQR = Double.isNaN(controlDt)
                            ? lqrFollower.getMotorPower(localizer.getPoseEstimate(), localizer.getVelocity())
                            : lqrFollower.getMotorPower(localizer.getPoseEstimate(), localizer.getVelocity(), controlDt);
                    if (lqrFollower.readyForExternalEndgame()) {
                        if (!lqrEndgame) {
                            lqrEndgame = true;
                            // A non-finite entry would poison the whole blend (NaN * 0 is still NaN).
                            endgameEntryPower = isFinite(powerVector) ? powerVector
                                    : isFinite(followerPowerLQR) ? followerPowerLQR : new Vector(0, 0, 0);
                            endgameTimer.reset();
                            tPid.reset();
                            hPid.reset();
                            resetMultipliers();
                        }
                        motors.setMinPowersToOvercomeFriction();
                        calculateGoToPointPower(currentPose);
                        double blend = Math.min(1, endgameTimer.seconds()
                                / Math.max(.001, Constants.LQRSplineConstants.endgameBlendSeconds));
                        blend = blend * blend * (3 - 2 * blend);
                        Vector command = powerVector;
                        if (!lqrFollower.isFinished(localizer.getPoseEstimate(), localizer.getVelocity()))
                            command = endgameEntryPower.scalarMultiply(1 - blend).add(powerVector.scalarMultiply(blend));
                        if (isFinite(command)) lqrFollower.recordExternalEndgameCommand(command);
                        sendCommand(command, true);
                    } else {
                        // A non-finite command (e.g. a poisoned internal state) brakes instead of
                        // leaving the previous command running.
                        sendCommand(followerPowerLQR, false);
                    }
                    if (measureUpdateCosts) lastFollowerSeconds = (System.nanoTime() - followerStart) * 1e-9;
                }
                break;
            case MANUAL:
                motors.setMotorPowerForced(speedVector);
                break;
        }
    }

    /** True while the robot is approaching the declared start; isDone remains false. */
    public boolean isAcquiringSpline() {
        return runMode == RunMode.LQRSpline && lqrAcquiring && !robotIsStuck && !sensorFault;
    }

    /** Uses the calibrated GoToPoint controller without advancing the trajectory's profile clock. */
    private boolean recoverSplineEntry(Pose predictedPose) {
        Pose measured = localizer.getPoseEstimate();
        double headingError = Vector.wrapAngle(lqrEntryPose.getHeading(AngleUnit.RADIANS)
                - measured.getHeading(AngleUnit.RADIANS));
        if (measured.distanceTo(lqrEntryPose, DistanceUnit.CM) <= ENTRY_POSITION_TOLERANCE_CM
                && Math.abs(Math.toDegrees(headingError)) <= ENTRY_HEADING_TOLERANCE_DEGREES && isAtRest()) {
            // Recovery changed the entry velocity. Rebuild once from the actual state rather than
            // using a moving-entry profile computed before recovery. Position is never overwritten.
            try {
                startPreparedLQR(curve, 0);
            } catch (RuntimeException failure) {
                stop();
                throw failure;
            }
            return false;
        }
        Pose savedTarget = targetPose, savedFalseTarget = falseTargetPose;
        boolean savedOnlyTarget = isOnlyTarget;
        try {
            targetPose = falseTargetPose = lqrEntryPose;
            isOnlyTarget = true;
            motors.setMinPowersToOvercomeFriction();
            calculateGoToPointPower(predictedPose);
            sendCommand(powerVector, true);
        } finally {
            targetPose = savedTarget;
            falseTargetPose = savedFalseTarget;
            isOnlyTarget = savedOnlyTarget;
        }
        return true;
    }

    /** Shared with the LQR endpoint: same calibrated gains and current stopping prediction. */
    private void calculateGoToPointPower(Pose currentPose) {
        boolean endpoint = runMode == RunMode.LQRSpline && lqrEndgame;
        if (endpoint) {
            tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
            hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);
            if (lqrFollower.isFinished(localizer.getPoseEstimate(), localizer.getVelocity())) {
                tPid.reset(); hPid.reset();
                powerVector = new Vector(0, 0, 0);
                return;
            }
        }
        Vector err = targetPose.subtract(currentPose).toVec();
        if (!isOnlyTarget && !endpoint) {
            falseTargetPose = calculateFalseTarget(targetPose);
            err = falseTargetPose.subtract(currentPose).toVec();
        }
        err.setHeading(angleWrapper(err.getHeading()));

        if (reachedTarget(10) && reachedHeading(5) && runMode != RunMode.CalibrateSplinePID) {
            lateralMultiplier = 1;
            headingMultiplier = 1;
            forwardMultiplier = 1;
            motors.resetMinPowersToOvercomeFriction();
            if (useFinalAdj && (!endpoint || (localizer.getVelocity().getMagnitude() <= velocityThreshold
                    && Math.abs(localizer.getVelocity().getHeading()) <= Math.toRadians(angularVelocityTolerance)))) {
                err = targetPose.subtract(localizer.getPoseEstimate()).toVec();
                tPid.setPIDF(tPIDCoeff_finalAdj.p, tPIDCoeff_finalAdj.i, tPIDCoeff_finalAdj.d, 0);
                hPid.setPIDF(hPIDCoeff_finalAdj.p, hPIDCoeff_finalAdj.i, hPIDCoeff_finalAdj.d, 0);
            }
        } else {
            if (getXError(DistanceUnit.CM) <= 3) lateralMultiplier = Lateral;
            if (getYError(DistanceUnit.CM) <= 3) forwardMultiplier = Forward;
            if (Math.abs(angleWrapper(err.getHeading())) <= Math.toRadians(3))
                headingMultiplier = Heading;
            if (runMode != RunMode.CalibrateSplinePID) {
                tPid.setPIDF(tPIDCoeff_GoToPoint.p, tPIDCoeff_GoToPoint.i, tPIDCoeff_GoToPoint.d, 0);
                hPid.setPIDF(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d, 0);
            } else {
                motors.resetMinPowersToOvercomeFriction();
                tPid.setPIDF(tPIDCoeff_SplineFollower.p, tPIDCoeff_SplineFollower.i, tPIDCoeff_SplineFollower.d, 0);
                hPid.setPID(hPIDCoeff_GoToPoint.p, hPIDCoeff_GoToPoint.i, hPIDCoeff_GoToPoint.d);
            }
        }

        double distance = Math.hypot(err.getX(), err.getY());
        if (distance <= 1e-6) {
            powerVector = new Vector(0, 0);
        } else {
            double calculatedCos = err.getX() / distance;
            double calculatedSin = err.getY() / distance;
            double translationalPower = tPid.calculate(-distance, 0);
            powerVector = new Vector(translationalPower * calculatedCos, translationalPower * calculatedSin);
        }

        double headingDiff = angleWrapper(err.getHeading());
        double headingPower = hPid.calculate(-headingDiff, 0);
        powerVector.setHeading(headingPower);
        powerVector = powerVector.rotate(localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS)).scaleToMagnitude_AngularAsWell(1);
        powerVector = new Vector(powerVector.getX() * lateralMultiplier, powerVector.getY() * forwardMultiplier, powerVector.getHeading() * headingMultiplier);
    }

    public void setMaxPower(double maxPower) {
        motors.setMaxPower(Range.clip(maxPower, 0, 1));
    }

    public boolean reachedTarget(double toleranceInCm) {
        if (runMode == RunMode.MANUAL || robotIsStuck) return true;
        Pose err;
        Pose robotPose = localizer.getPoseEstimate();
        if (targetPose.getX(DistanceUnit.CM) != WAIT_TIME_VARIABLE)
            err = targetPose.subtract(robotPose);
        else err = lastTarget.subtract(robotPose);
        return err.toVec().getMagnitude() <= toleranceInCm;
    }

    public boolean reachedHeading(double toleranceInDegrees) {
        if (runMode == RunMode.MANUAL) return true;
        Pose error;
        if (targetPose.getX(DistanceUnit.CM) != WAIT_TIME_VARIABLE)
            error = targetPose.subtract(localizer.getPoseEstimate());
        else error = lastTarget.subtract(localizer.getPoseEstimate());
        return Math.abs(Math.toDegrees(angleWrapper(error.getHeading(AngleUnit.RADIANS)))) <= toleranceInDegrees;
    }

    public double getXError(DistanceUnit distanceUnit) {
        Pose currPose = localizer.getPoseEstimate();
        return Math.abs(targetPose.getX(distanceUnit) - currPose.getX(distanceUnit));
    }

    public double getYError(DistanceUnit distanceUnit) {
        Pose currPose = localizer.getPoseEstimate();
        return Math.abs(targetPose.getY(distanceUnit) - currPose.getY(distanceUnit));
    }

    public double getHeadingError(AngleUnit angleUnit) {
        Pose currPose = localizer.getPoseEstimate();
        return Math.abs(angleWrapper(targetPose.getHeading(angleUnit) - currPose.getHeading(angleUnit)));
    }

    private void checkIfRobotIsStuck() {
        Vector velocity = localizer.getVelocity();
        // Reset on EVERY moving sample, including backwards motion from an external push.
        robotIsStuck = stallDetector.update(timerSinceStart.seconds(), !trajectoryDone,
                velocity.getMagnitude(), velocity.getHeading(), velocityThreshold,
                Math.toRadians(angularVelocityTolerance), Constants.GoToPointConstants.stuckTimeoutSeconds);
    }

    public Pose getTarget() {
        return targetPose;
    }

    public boolean isDone() {
        if (runMode == RunMode.MANUAL || robotIsStuck || sensorFault) return true;
        return trajectoryDone;
    }

    public void errorTelemetry(boolean updated) {
        Pose error;
        if (targetPose.getX(DistanceUnit.CM) != WAIT_TIME_VARIABLE)
            error = targetPose.subtract(localizer.getPoseEstimate());
        else error = lastTarget.subtract(localizer.getPoseEstimate());
        targetTelemetry(true);
        telemetry.addData("error x", error.getX(DistanceUnit.CM));
        telemetry.addData("error y", error.getY(DistanceUnit.CM));
        telemetry.addData("error heading", error.getHeading(AngleUnit.DEGREES));

        telemetry.addData("Dist", Math.hypot(error.getX(DistanceUnit.CM), error.getY(DistanceUnit.CM)));
        telemetry.addData("is Done", (reachedTarget(3) && reachedHeading(2) && stopped()));
        telemetry.addData("Stopped", stopped());
        telemetry.addData("Target", (reachedTarget(3)));
        telemetry.addData("Target heading", (reachedHeading(2)));
        telemetry.addData("Condition", Math.abs(Math.toDegrees(angleWrapper(error.getHeading(AngleUnit.RADIANS)))));
        telemetry.addData("Robot is Stuck", robotIsStuck);
        if (!updated) telemetry.update();
    }

    public void noGoZoneTelemetry(boolean updated) {
        telemetry.addData("target positions", targetPositions);
        telemetry.addData("number of targets", n);
        telemetry.addData("will avoid zone", goingToNewTargetForAvoidingNoGoZone);
        if (!updated) telemetry.update();
    }

    public void targetTelemetry(boolean updated) {
        if (targetPose.getX(DistanceUnit.CM) != WAIT_TIME_VARIABLE) {
            telemetry.addData("Target", targetPose.toString());
        } else {
            telemetry.addData("Target", lastTarget.toString());
        }
        if (!updated) telemetry.update();
    }

    public void currentPosTelemetry(boolean updated) {
        Pose currPos = getCurrentPos();
        telemetry.addData("POS", currPos.toString());
        telemetry.addData("Predicted pos", localizer.getPredictedPoseEstimate().toString());
        if (!updated) telemetry.update();
    }

    public void PinPointErrorTelemetry(boolean updated) {
        telemetry.addData("Frequency", localizer.odo.getFrequency());
        telemetry.addData("Loop Time", localizer.odo.getLoopTime());
        telemetry.addData("Status", localizer.odo.getDeviceStatus());
        telemetry.addData("EncX value", localizer.odo.getEncoderX());
        telemetry.addData("EncY value", localizer.odo.getEncoderY());
        telemetry.addData("Pos X value", localizer.odo.getPosX());
        telemetry.addData("Pos Y value", localizer.odo.getPosY());
        telemetry.addData("Vel X value", localizer.odo.getVelX() / 10.00);
        telemetry.addData("Vel Y value", localizer.odo.getVelY() / 10.00);

        if (!updated) telemetry.update();
    }

    public double getTimeSinceTrajectoryStart(TimeUnit unit) {
        switch (unit) {
            case MILLISECONDS:
                return timerSinceStart.milliseconds();
            case SECONDS:
                return timerSinceStart.seconds();
            case NANOSECONDS:
                return timerSinceStart.nanoseconds();
            case MINUTES:
                return timerSinceStart.seconds() / 60.0;
            case HOURS:
                return timerSinceStart.seconds() / 3600.0;
            default:
                if (!disableWarningErrors)
                    throw new IllegalArgumentException("Are you serious you need it in " + unit + " \uD83D\uDE02");
                else return 0;
        }
    }

    public void stop() {
        motors.setMotorPower(0, 0, 0, 0);
        n = 0;
        targetPositions.clear();
        lqrAcquiring = false;
        // Holding the old endpoint must not restart a follower after an explicit stop.
        speedVector = new Vector(0, 0, 0);
        runMode = RunMode.MANUAL;
        trajectoryDone = true;
    }

    public Pose getCurrentPos() {
        return localizer.getPoseEstimate();
    }

    public void hardResetPos(Pose newPose) {
        targetPose = newPose;
        motors.setMotorPower(0, 0, 0, 0);
        localizer.resetPosition(newPose);
        timer.reset();
        tPid.reset();
        hPid.reset();
    }

    public void drive(Gamepad gamepad) {
        motors.resetMinPowersToOvercomeFriction();

        double forward = -gamepad.left_stick_y * motors.getDriveMultiplier();
        double strafe = gamepad.left_stick_x * motors.getDriveMultiplier();
        double turn = gamepad.right_stick_x * motors.getDriveMultiplier();

        Vector drive = new Vector(strafe, forward, turn);
        if (drive.getMagnitude() <= 0.05) {
            drive.scalarMultiply(0);
        }

        motors.setMotorPowerForced(drive);
    }

    public void driveFieldCentric(Gamepad gamepad, double angle) {
        motors.resetMinPowersToOvercomeFriction();

        double forward = (-gamepad.left_stick_y * motors.getDriveMultiplier());
        double strafe = (gamepad.left_stick_x * motors.getDriveMultiplier());
        double turn = (gamepad.right_stick_x * motors.getDriveMultiplier());

        Vector drive = new Vector(strafe, forward, turn).rotate(angle);
        if (drive.getMagnitude() <= 0.05) {
            drive.scalarMultiply(0);
        }

        motors.setMotorPowerForced(drive);
    }

    public double smoothControls(double value) {
        return 0.5 * Math.tan(1.12 * value);
    }

    /**
     * @param topLeftCorner                         the top left corner of the defined zone
     * @param bottomRightCorner                     the bottom right corner of the defined zone
     * @param smoothingDistanceInCaseAvoidingNeeded the distance used to accelerate to a corner for not stopping between them (if necessary)
     *                                              the higher this is the more the robot will drift after switching to another target
     *                                              the lower this is the slower it will switch between corners(it will stop in the corner, then continue to the next one/to the final target)
     */
    public void setNoGoZone(Pose topLeftCorner, Pose bottomRightCorner, double smoothingDistanceInCaseAvoidingNeeded) {
        this.smoothingDist = smoothingDistanceInCaseAvoidingNeeded;
        this.topLeftCorner = topLeftCorner;
        this.topRightCorner = new Pose(bottomRightCorner.getX(DistanceUnit.CM), topLeftCorner.getY(DistanceUnit.CM), DistanceUnit.CM);
        this.bottomRightCorner = bottomRightCorner;
        this.bottomLeftCorner = new Pose(topLeftCorner.getX(DistanceUnit.CM), bottomRightCorner.getY(DistanceUnit.CM), DistanceUnit.CM);
        if (!disableWarningErrors && topLeftCorner.getX(DistanceUnit.CM) >= bottomRightCorner.getX(DistanceUnit.CM) || topLeftCorner.getY(DistanceUnit.CM) <= bottomRightCorner.getY(DistanceUnit.CM))
            throw new IllegalArgumentException("Zona no go definita gresit. Deschide desmos si verifica.");
        noGoZone = true;
        willEnterNoGoZone = false;
    }

    public void disableNoGoZone() {
        this.topLeftCorner = new Pose();
        this.topRightCorner = new Pose();
        this.bottomRightCorner = new Pose();
        this.bottomLeftCorner = new Pose();
        noGoZone = false;
        willEnterNoGoZone = false;
    }

    public boolean checkIfInsideNoGoZone(Pose startPose, Pose targetPose) {
        return segmentIntersectsRect(startPose, targetPose);
    }


    public void recalibrateTargetToAvoidNoGoZone() {
        willEnterNoGoZone = false;
        goingToNewTargetForAvoidingNoGoZone = true;
        lastTarget = targetPose;
        if (customTolerance) lastTolerance = tolerance;
        lastShouldWaitToStop = shouldWaitToStop;
        Queue<Pose> targetPoses = findBestCorners(localizer.getPoseEstimate(), targetPose);
        if (targetPoses == null) {
            goingToNewTargetForAvoidingNoGoZone = false;
            willEnterNoGoZone = false;
            noGoZone = true;

            this.shouldWaitToStop = lastShouldWaitToStop;
            this.runMode = RunMode.PID;
            this.targetPose = lastTarget;
            targetPositions.clear();
            trajectoryDone = false;
            isOnlyTarget = true;
            startAngleTraj = localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS);
            customTolerance = true;
            robotIsStuck = false;
            timerSinceStart.reset();
            this.tolerance = lastTolerance;
            stallDetector.reset();
        } else setTargetsList(targetPoses, smoothingDist);
    }

    public Queue<Pose> findBestCorners(Pose start, Pose target) {
        double left = topLeftCorner.getX(DistanceUnit.CM);
        double right = bottomRightCorner.getX(DistanceUnit.CM);
        double top = topLeftCorner.getY(DistanceUnit.CM);
        double bottom = bottomRightCorner.getY(DistanceUnit.CM);

        // If start/target fall inside inflated rect, push them to nearest outside point (not a corner)
        Pose s = pointInRect(start, left, right, bottom, top) ? clampToOutside(start) : start;
        Pose t = pointInRect(target, left, right, bottom, top) ? clampToOutside(target) : target;

        Pose[] corners = new Pose[]{topLeftCorner, // TL
                topRightCorner, // TR
                bottomRightCorner, // BR
                bottomLeftCorner  // BL
        };
        Pose[] cornersWithTolerance = new Pose[]{topLeftCorner.add(new Pose(-robotWidthInCMs / 2, robotLengthInCMs / 2, DistanceUnit.CM)), // TL
                topRightCorner.add(new Pose(robotWidthInCMs / 2, robotLengthInCMs / 2, DistanceUnit.CM)), // TR
                bottomRightCorner.add(new Pose(robotWidthInCMs / 2, -robotLengthInCMs / 2, DistanceUnit.CM)), // BR
                bottomLeftCorner.add(new Pose(-robotWidthInCMs / 2, -robotLengthInCMs / 2, DistanceUnit.CM))  // BL
        };
        Pose bestCorner = new Pose();
        double minDist = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            Pose c = corners[i];
            if (!segmentIntersectsRect(s, c) && !segmentIntersectsRect(c, t) && isPoseInsideTheField(cornersWithTolerance[i])) {
                if (minDist > c.distanceTo(s, DistanceUnit.CM)) {
                    minDist = c.distanceTo(s, DistanceUnit.CM);
                    bestCorner = cornersWithTolerance[i];
                }
            }
        }
        if (minDist != Double.MAX_VALUE) {
            Queue<Pose> poses = new LinkedList<>();
            poses.add(bestCorner);
            return poses;
        }
        double a = Double.MAX_VALUE;
        double b = Double.MAX_VALUE;
        double c = Double.MAX_VALUE;
        double d = Double.MAX_VALUE;
        if (isPoseInsideTheField(cornersWithTolerance[2]))
            a = bottomRightCorner.distanceTo(targetPose, DistanceUnit.CM);
        if (isPoseInsideTheField(cornersWithTolerance[3]))
            b = bottomLeftCorner.distanceTo(targetPose, DistanceUnit.CM);
        if (isPoseInsideTheField(cornersWithTolerance[0]))
            c = topLeftCorner.distanceTo(targetPose, DistanceUnit.CM);
        if (isPoseInsideTheField(cornersWithTolerance[1]))
            d = topRightCorner.distanceTo(targetPose, DistanceUnit.CM);
        Pose bestCornerWithTolerance;

        minDist = Math.min(Math.min(Math.min(a, b), c), d);
        if (minDist == a && a != Double.MAX_VALUE) {
            bestCornerWithTolerance = cornersWithTolerance[2];
            bestCorner = bottomRightCorner;
        } else if (minDist == b && b != Double.MAX_VALUE) {
            bestCornerWithTolerance = cornersWithTolerance[3];
            bestCorner = bottomLeftCorner;
        } else if (minDist == c && c != Double.MAX_VALUE) {
            bestCornerWithTolerance = cornersWithTolerance[0];
            bestCorner = topLeftCorner;
        } else if (d != Double.MAX_VALUE) {
            bestCornerWithTolerance = cornersWithTolerance[1];
            bestCorner = topRightCorner;
        } else if (!disableWarningErrors) {
            throw new RuntimeException("no go zone can not be avoided");
        } else return null;
        Queue<Pose> bestCorners = new LinkedList<>();

        for (int i = 0; i < 4; i++) {
            Pose corner = corners[i];
            if (bestCorner != corner && areAdjacentAxisAligned(corner, bestCorner) && !segmentIntersectsRect(corner, s) && isPoseInsideTheField(cornersWithTolerance[i])) {
                bestCorners.add(cornersWithTolerance[i]);
                break;
            }
        }
        if (bestCorners.isEmpty()) {
            if (!disableWarningErrors) throw new RuntimeException("no go zone can not be avoided");
            else return null;
        }
        bestCorners.add(bestCornerWithTolerance);
        return bestCorners;
    }

    private static final double EPS = 1e-10;

    public boolean areAdjacentAxisAligned(Pose a, Pose b) {
        double ax = a.getX(DistanceUnit.CM), ay = a.getY(DistanceUnit.CM);
        double bx = b.getX(DistanceUnit.CM), by = b.getY(DistanceUnit.CM);

        return (ax == bx) || (ay == by); // exactly one coordinate matches
    }


    public double getError(DistanceUnit distanceUnit) {
        Pose err = targetPose.subtract(getCurrentPos());
        return Math.hypot(err.getX(distanceUnit), err.getY(distanceUnit));
    }

    public double getTrajectoryCount() {
        return n - targetPositions.size() + 1;
    }

    public void resetPosition(Pose startPose) {
        motors.setMotorPower(0, 0, 0, 0);
        localizer.resetPosition(startPose);

        targetPose = startPose;
        timer.reset();
        tPid.reset();
        hPid.reset();
    }

    private boolean pointInRect(Pose p, double left, double right, double bottom, double top) {
        double x = p.getX(DistanceUnit.CM), y = p.getY(DistanceUnit.CM);
        return x > left && x < right && y > bottom && y < top && isPoseInsideTheField(p); // strict interior
    }

    private Pose clampToOutside(Pose a) {
        if (!disableWarningErrors)
            throw new IllegalArgumentException("Target or start is inside no go zone or outside the field");
        else return a;
    }

    public Pose getLastTarget() {
        if (goingToNewTargetForAvoidingNoGoZone && willEnterNoGoZone) return lastTarget;
        else return new Pose(WAIT_TIME_VARIABLE, WAIT_TIME_VARIABLE, DistanceUnit.CM);
    }

    Pose eps = new Pose(0.1, -0.1, DistanceUnit.CM);

    private boolean segmentIntersectsRect(Pose a, Pose b) {
        return segmentsIntersect(a, b, topLeftCorner.subtract(eps), topRightCorner.add(eps)) || // top
                segmentsIntersect(a, b, topRightCorner.add(eps), bottomRightCorner.subtract(eps)) || // right
                segmentsIntersect(a, b, bottomRightCorner.subtract(eps), bottomLeftCorner.add(eps)) || // bottom
                segmentsIntersect(a, b, bottomLeftCorner.add(eps), topLeftCorner.subtract(eps));   // left
    }

    private static boolean segmentsIntersect(Pose p1, Pose q1, Pose p2, Pose q2) {
        int o1 = orientation(p1, q1, p2);
        int o2 = orientation(p1, q1, q2);
        int o3 = orientation(p2, q2, p1);
        int o4 = orientation(p2, q2, q1);

        // Proper intersection: strict opposite orientations
        return o1 * o2 < 0 && o3 * o4 < 0;
    }

    private static int orientation(Pose a, Pose b, Pose c) {
        Vector aVec = new Vector(a);
        Vector bVec = new Vector(b);
        Vector cVec = new Vector(c);

        // cross( b - a, c - a )
        double val = Vector.crossProduct(bVec.subtract(aVec), cVec.subtract(aVec));
        if (Math.abs(val) <= EPS) return 0;
        return val > 0 ? +1 : -1;  // +1: CCW, -1: CW
    }

    public double getPercentageOfTrajectoryDone() {
        if (runMode == RunMode.Spline) {
            return follower.percentageOfTrajectoryThatIsDone();
        } else if (runMode == RunMode.LQRSpline) {
            return lqrFollower != null ? lqrFollower.percentageOfTrajectoryThatIsDone() : 0;
        } else if (runMode != RunMode.MANUAL) {
            double currentDistToTarget = targetPose.distanceTo(localizer.getPoseEstimate(), DistanceUnit.CM);
            return (100.0 - currentDistToTarget / initialDistance * 100.0);
        }
        return 0;
    }

    private double angleWrapper(double angle) {
        angle %= (2.0 * Math.PI);
        if (angle > Math.PI) angle -= 2.0 * Math.PI;
        if (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    public Localizer getLocalizerInstance() {
        return localizer;
    }

    public boolean isPoseInsideTheField(Pose target) {
        return target.getX(DistanceUnit.CM) >= -183 && target.getX(DistanceUnit.CM) <= 183 &&
                target.getY(DistanceUnit.CM) >= -183 && target.getY(DistanceUnit.CM) <= 183;
    }

    public enum RunMode {
        PID, MANUAL, Spline, LQRSpline, CalibrateSplinePID
    }
}
