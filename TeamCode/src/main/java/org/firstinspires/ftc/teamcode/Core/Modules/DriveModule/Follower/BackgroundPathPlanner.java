package org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.Spline;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.util.EnumMap;
import java.util.Map;
import java.util.WeakHashMap;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.FutureTask;
import java.util.concurrent.CancellationException;

/**
 * Plans every BezierSpline on a background thread the moment it is built, so a later
 * setSpline_withLQR call can reuse a completed profile. Unfinished plans may still delay a start.
 * <p>
 * Each spline declares its heading before notification, so only that version is planned.
 * A plan is reused only when geometry, heading, rest state and planning settings still match.
 */
final class BackgroundPathPlanner implements BezierSpline.CreationListener, OpModeManagerNotifier.Notifications {
    enum Mode { FIXED, TANGENTIAL, REVERSED, INTERPOLATED }

    /** A ready follower and the spline copy it follows. */
    static final class Prepared {
        final Spline trajectory;
        final LQRSplineFollower follower;

        private Prepared(Spline trajectory, LQRSplineFollower follower) {
            this.trajectory = trajectory;
            this.follower = follower;
        }
    }

    private static final class Plan {
        final BezierSpline trajectory;
        final FutureTask<LQRSplineFollower> follower;
        final LQRSplineFollower.PlanningSettings settings;
        final double targetAngle;

        Plan(BezierSpline trajectory, FutureTask<LQRSplineFollower> follower, LQRSplineFollower.PlanningSettings settings, double targetAngle) {
            this.trajectory = trajectory;
            this.follower = follower;
            this.settings = settings;
            this.targetAngle = targetAngle;
        }
    }

    private final Telemetry telemetry;
    private volatile boolean closed;
    private OpModeManagerImpl opModeManager;

    void registerLifecycle() {
        opModeManager = OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity());
        if (opModeManager != null) opModeManager.registerListener(this);
    }

    @Override public void onOpModePreInit(OpMode opMode) { }
    @Override public void onOpModePreStart(OpMode opMode) { }
    @Override public void onOpModePostStop(OpMode opMode) { shutdown(); }

    // Keyed by the caller's spline object, weakly, so paths the OpMode drops are not kept alive here.
    private final Map<BezierSpline, EnumMap<Mode, Plan>> plans = new WeakHashMap<>();
    private final ExecutorService executor = Executors.newSingleThreadExecutor(runnable -> {
        Thread thread = new Thread(runnable, "speedi-path-planner");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        return thread;
    });

    BackgroundPathPlanner(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    /** Which background plan a start request would use, or null if it cannot be planned ahead. */
    static Mode modeOf(Spline trajectory) {
        if (!(trajectory instanceof BezierSpline)) return null;
        switch (((BezierSpline) trajectory).getHeadingType()) {
            case FIXED: return Mode.FIXED;
            case INTERPOLATED: return Mode.INTERPOLATED;
            case REVERSED_TANGENTIAL: return Mode.REVERSED;
            default: return Mode.TANGENTIAL;
        }
    }

    @Override
    public void splineCreated(BezierSpline spline) {
        if (spline.getLength() > 1e-6) submit(spline, modeOf(spline));
    }

    private synchronized void submit(BezierSpline spline, Mode mode) {
        if (closed) return;
        BezierSpline copy = spline.copy();
        double targetAngle = copy.getTargetAngle();
        LQRSplineFollower.PlanningSettings settings = LQRSplineFollower.PlanningSettings.capture();
        FutureTask<LQRSplineFollower> follower;
        try {
            follower = new FutureTask<>(() -> new LQRSplineFollower(copy, telemetry, 0, 0, settings));
            executor.execute(follower);
        } catch (RuntimeException shutDown) {
            return;
        }
        synchronized (plans) {
            EnumMap<Mode, Plan> modes = plans.get(spline);
            if (modes == null) plans.put(spline, modes = new EnumMap<>(Mode.class));
            modes.put(mode, new Plan(copy, follower, settings, targetAngle));
        }
    }

    /**
     * Hands over the background plan for a rest-to-rest start, waiting for it if it is being planned
     * right now. Each plan is used once.
     *
     * @return null when there is no usable plan and the caller should plan on the spot
     */
    Prepared take(Spline trajectory, Mode mode) {
        if (closed) throw new CancellationException("Path planner is closed");
        if (mode == null || !(trajectory instanceof BezierSpline)) return null;
        BezierSpline spline = (BezierSpline) trajectory;
        Plan plan;
        synchronized (plans) {
            EnumMap<Mode, Plan> modes = plans.get(spline);
            plan = modes == null ? null : modes.get(mode);
        }
        if (plan == null) return null;
        try {
            if (!plan.trajectory.hasSameGeometry(spline)) {
                plan.follower.cancel(true);
                throw new IllegalStateException("Spline geometry changed after construction; build a new spline before planning it");
            }
            boolean stale = modeOf(spline) != mode
                    || Math.abs(Vector.wrapAngle(plan.trajectory.heading(0) - spline.heading(0))) > 1e-9
                    || (mode == Mode.FIXED && plan.targetAngle != spline.getTargetAngle())
                    || (mode == Mode.INTERPOLATED && !sameInterpolation(plan.trajectory, spline))
                    || !plan.settings.isCurrent();
            if (stale) {
                plan.follower.cancel(true);
                return null;
            }
            // FutureTask claims execution atomically. Queued work runs here; running work is awaited.
            // Keep it registered until get() completes so STOP can also cancel a waiting caller.
            plan.follower.run();
            LQRSplineFollower follower = plan.follower.get();
            if (closed) throw new CancellationException("Path planner closed while planning");
            return new Prepared(plan.trajectory, follower);
        } catch (ExecutionException failure) {
            Throwable cause = failure.getCause();
            if (cause instanceof RuntimeException) throw (RuntimeException) cause;
            throw new IllegalStateException("Background path planning failed", cause);
        } catch (InterruptedException interrupted) {
            plan.follower.cancel(true);
            Thread.currentThread().interrupt();
            throw new CancellationException("Interrupted while waiting for a path plan");
        } finally {
            synchronized (plans) {
                EnumMap<Mode, Plan> modes = plans.get(spline);
                if (modes != null && modes.get(mode) == plan) modes.remove(mode);
            }
        }
    }

    private static boolean sameInterpolation(BezierSpline a, BezierSpline b) {
        return b.hasHeadingInterpolation() && b.getTargetAngle() == Double.POSITIVE_INFINITY
                && a.getInterpolationStart() == b.getInterpolationStart()
                && a.getInterpolationEnd() == b.getInterpolationEnd()
                && a.getTurnFrom() == b.getTurnFrom() && a.getTurnTo() == b.getTurnTo();
    }

    synchronized void shutdown() {
        if (closed) return;
        closed = true;
        BezierSpline.clearCreationListener(this);
        if (opModeManager != null) opModeManager.unregisterListener(this);
        // cancel() also releases waiters for tasks that shutdownNow() removes from the queue.
        synchronized (plans) {
            for (EnumMap<Mode, Plan> modes : plans.values())
                for (Plan plan : modes.values()) plan.follower.cancel(true);
            plans.clear();
        }
        executor.shutdownNow();
    }
}
