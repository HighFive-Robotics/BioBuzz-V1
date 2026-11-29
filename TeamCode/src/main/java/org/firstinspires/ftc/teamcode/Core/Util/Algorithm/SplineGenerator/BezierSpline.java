package org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.FollowerConstants.resolution;

import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

import java.util.ArrayList;
import java.util.List;

public class BezierSpline implements Spline {

    /** Heading is declared with the path, in radians (clockwise positive). */
    public enum HeadingType { FIXED, TANGENTIAL, REVERSED_TANGENTIAL, INTERPOLATED }

    private static final class Heading {
        private final HeadingType type;
        private final double start, end, from, to;

        private Heading(HeadingType type, double start, double end, double from, double to) {
            if (!Double.isFinite(start) || !Double.isFinite(end))
                throw new IllegalArgumentException("Headings must be finite");
            if (!(from >= 0 && to <= 1 && from < to))
                throw new IllegalArgumentException("Need 0 <= turnFrom < turnTo <= 1");
            this.type = type;
            this.start = start; this.end = end; this.from = from; this.to = to;
        }

        public static Heading fixed(double radians) { return new Heading(HeadingType.FIXED, radians, radians, 0, 1); }
        public static Heading tangential() { return new Heading(HeadingType.TANGENTIAL, 0, 0, 0, 1); }
        public static Heading reversedTangential() { return new Heading(HeadingType.REVERSED_TANGENTIAL, 0, 0, 0, 1); }
        public static Heading interpolated(double start, double end) { return interpolated(start, end, 0, 1); }
        public static Heading interpolated(double start, double end, double from, double to) {
            return new Heading(HeadingType.INTERPOLATED, start, end, from, to);
        }
    }

    private HeadingType tangentType = HeadingType.TANGENTIAL;

    public HeadingType getHeadingType() {
        if (Double.isFinite(targetAngle)) return HeadingType.FIXED;
        if (hasHeadingInterpolation()) return HeadingType.INTERPOLATED;
        return tangentType;
    }

    private List<CubicBezierCurve> curves = new ArrayList<>();
    double targetAngle = Double.POSITIVE_INFINITY;
    double firstAngle = 0;
    // Heading interpolation: the robot turns from interpolationStart to interpolationEnd between
    // the fractions turnFrom and turnTo of the path length, whatever direction the path takes.
    private double interpolationStart = Double.NaN, interpolationEnd = Double.NaN;
    private double turnFrom = 0, turnTo = 1;
    private double length = 0;
    private double[][] dashboardDrawingPoints = new double[2][resolution + 1];
    private final int searchStepLimit_BinarySearch = 10;
    private ArrayList<Double> lengthArray = new ArrayList<>();

    private BezierSpline() {
        this.curves = new ArrayList<>();
    }

    /**
     * Interpolates the knots with continuous first and second derivatives (hence continuous
     * curvature wherever the tangent is nonzero). End derivatives are per segment parameter,
     * in cm; they set both the direction and length of the first/last control handles.
     */
    private static BezierSpline interpolate(Heading heading, Vector startDerivative, Vector endDerivative, Vector... knots) {
        if (knots.length < 2) throw new IllegalArgumentException("At least two knots are required");
        int n = knots.length;
        Vector[] derivative = new Vector[n];
        double[] diagonal = new double[n];
        derivative[0] = startDerivative;
        derivative[n - 1] = endDerivative;
        diagonal[0] = 1;
        for (int i = 1; i < n - 1; i++) {
            Vector rhs = knots[i + 1].subtract(knots[i - 1]).scalarMultiply(3);
            if (i == n - 2) rhs = rhs.subtract(endDerivative);
            double lower = i == 1 ? 1 : 1 / diagonal[i - 1];
            diagonal[i] = 4 - (i == 1 ? 0 : lower);
            derivative[i] = rhs.subtract(derivative[i - 1].scalarMultiply(lower));
        }
        for (int i = n - 2; i > 0; i--) {
            Vector rhs = i == n - 2 ? derivative[i] : derivative[i].subtract(derivative[i + 1]);
            derivative[i] = rhs.scalarDivide(diagonal[i]);
        }
        CubicBezierCurve[] segments = new CubicBezierCurve[n - 1];
        for (int i = 0; i < n - 1; i++) {
            segments[i] = new CubicBezierCurve(knots[i], knots[i].add(derivative[i].scalarDivide(3)),
                    knots[i + 1].subtract(derivative[i + 1].scalarDivide(3)), knots[i + 1]);
        }
        return new BezierSpline(heading, segments);
    }

    // Numerical continuity tolerances, not a speed-independent allowance for physical steps.
    public static final double JOIN_TANGENT_TOLERANCE = 1e-6;
    public static final double JOIN_CURVATURE_TOLERANCE = 1e-7;

    /**
     * Whether the robot has to be standing still where these two pieces of path meet: a direction
     * change it cannot drive through, or a curvature step it cannot follow at speed. Used both for the
     * joints INSIDE a spline and for the joint between two chained splines, so the planner and the
     * chain handover always agree on what counts as smooth.
     */
    public static boolean requiresStopBetween(Spline before, Spline after) {
        boolean corner = Math.abs(Vector.wrapAngle(before.firstDerivative(1).getRelativeHeading()
                - after.firstDerivative(0).getRelativeHeading())) > JOIN_TANGENT_TOLERANCE;
        boolean curvatureJump = Math.abs(before.curvatureOfThePath(1)
                - after.curvatureOfThePath(0)) > JOIN_CURVATURE_TOLERANCE;
        boolean headingJump = Math.abs(Vector.wrapAngle(before.heading(1) - after.heading(0))) > 1e-5;
        boolean headingRateJump = Math.abs(endpointHeadingRate(before, true)
                - endpointHeadingRate(after, false)) > 1e-5;
        return corner || curvatureJump || headingJump || headingRateJump;
    }

    static double endpointHeadingRate(Spline spline, boolean end) {
        if (spline instanceof SplineChain) return ((SplineChain) spline).endpointHeadingRate(end);
        if (spline instanceof BezierSpline) {
            BezierSpline bezier = (BezierSpline) spline;
            if (Double.isFinite(bezier.targetAngle)) return 0;
            if (bezier.hasHeadingInterpolation()) {
                // Partial windows ease to zero rate; full-path interpolation is linear in arc length.
                return bezier.turnFrom == 0 && bezier.turnTo == 1 && bezier.length > 0
                        ? Vector.wrapAngle(bezier.interpolationEnd - bezier.interpolationStart) / bezier.length : 0;
            }
            if (bezier.curves.isEmpty()) return 0;
            return endpointHeadingRate(bezier.curves.get(end ? bezier.curves.size() - 1 : 0), end);
        }
        if (spline instanceof CubicBezierCurve)
            return Double.isFinite(spline.getTargetAngle()) ? 0 : -spline.curvatureOfThePath(end ? 1 : 0);
        // One-sided estimate for custom spline implementations.
        double ds = Math.min(0.01, spline.getLength() / 4);
        if (!(ds > 0)) return 0;
        double s = end ? spline.getLength() : 0;
        double sign = end ? -1 : 1;
        double h0 = spline.heading(end ? 1 : 0);
        double h1 = Vector.wrapAngle(spline.heading(spline.getTAtLength(s + sign * ds)) - h0);
        double h2 = Vector.wrapAngle(spline.heading(spline.getTAtLength(s + sign * 2 * ds)) - h0);
        return sign * (4 * h1 - h2) / (2 * ds);
    }

    @Override
    public double[] getMandatoryStops() {
        List<Double> stops = new ArrayList<>();
        for (int i = 1; i < curves.size(); i++) {
            CubicBezierCurve before = curves.get(i - 1), after = curves.get(i);
            if (before.calculate(1).subtract(after.calculate(0)).getMagnitude() > 1e-6)
                throw new IllegalArgumentException("Spline segments must meet at the same position");
            double t = i / (double) curves.size();
            // Evaluate each side in its own segment; floating-point indexing at a join is ambiguous.
            // Interpolated headings are continuous by construction, even through a geometric corner.
            double left = hasHeadingInterpolation() && targetAngle == Double.POSITIVE_INFINITY ? 0 : segmentHeading(i - 1, 1);
            double right = hasHeadingInterpolation() && targetAngle == Double.POSITIVE_INFINITY ? 0 : segmentHeading(i, 0);
            if (Math.abs(Vector.wrapAngle(left - right)) > 1e-5)
                throw new IllegalArgumentException("Discontinuous spline heading requires a stationary turn or a continuous heading path");
            boolean corner = Math.abs(Vector.wrapAngle(before.firstDerivative(1).getRelativeHeading()
                    - after.firstDerivative(0).getRelativeHeading())) > JOIN_TANGENT_TOLERANCE;
            boolean curvatureJump = Math.abs(before.curvatureOfThePath(1) - after.curvatureOfThePath(0)) > JOIN_CURVATURE_TOLERANCE;
            boolean headingRateJump = targetAngle == Double.POSITIVE_INFINITY && !hasHeadingInterpolation()
                    && Math.abs(endpointHeadingRate(before, true) - endpointHeadingRate(after, false)) > 1e-5;
            if (corner || curvatureJump || headingRateJump) stops.add(getLengthAt(t));
        }
        double[] result = new double[stops.size()];
        for (int i = 0; i < result.length; i++) result[i] = stops.get(i);
        return result;
    }

    /** Every path must explicitly declare its heading type before background planning starts. */
    private BezierSpline(Heading heading, CubicBezierCurve... curves) {
        if (heading == null) throw new IllegalArgumentException("Declare a spline heading type");
        if (curves == null || curves.length == 0) throw new IllegalArgumentException("A spline needs at least one curve");
        for (CubicBezierCurve curve : curves) addCurve(curve);
        computeLength();
        switch (heading.type) {
            case FIXED:
                setTargetHeading(heading.end);
                firstAngle = heading.start;
                break;
            case INTERPOLATED:
                setHeadingInterpolation(heading.start, heading.end, heading.from, heading.to);
                break;
            default:
                // Segment-level headings must not override the declared tangential type.
                for (CubicBezierCurve curve : this.curves) {
                    if (curve.getTargetAngle() != Double.POSITIVE_INFINITY)
                        throw new IllegalArgumentException("Tangential paths need curves without fixed headings");
                }
                tangentType = heading.type;
                firstAngle = Math.PI / 2 - firstDerivative(0).getRelativeHeading()
                        + (heading.type == HeadingType.REVERSED_TANGENTIAL ? Math.PI : 0);
        }
        announceCreated(this);
    }

    /** Front of the robot follows the travel direction. */
    public static BezierSpline withTangentialHeading(CubicBezierCurve... curves) {
        return new BezierSpline(Heading.tangential(), curves);
    }

    /** Back of the robot follows the travel direction. */
    public static BezierSpline withReversedTangentialHeading(CubicBezierCurve... curves) {
        return new BezierSpline(Heading.reversedTangential(), curves);
    }

    /** Holds a fixed heading in radians, clockwise positive. */
    public static BezierSpline withFixedHeading(double heading, CubicBezierCurve... curves) {
        return new BezierSpline(Heading.fixed(heading), curves);
    }

    /** Smooth C2 geometry through knots, with the front following the travel direction. */
    public static BezierSpline withTangentialHeading(Vector startDerivative, Vector endDerivative, Vector... knots) {
        return interpolate(Heading.tangential(), startDerivative, endDerivative, knots);
    }

    /** Smooth C2 geometry through knots, travelling backwards. */
    public static BezierSpline withReversedTangentialHeading(Vector startDerivative, Vector endDerivative, Vector... knots) {
        return interpolate(Heading.reversedTangential(), startDerivative, endDerivative, knots);
    }

    /** Smooth C2 geometry through knots, holding a fixed heading. */
    public static BezierSpline withFixedHeading(double heading, Vector startDerivative, Vector endDerivative, Vector... knots) {
        return interpolate(Heading.fixed(heading), startDerivative, endDerivative, knots);
    }

    public static BezierSpline withHeadingInterpolation(double startHeading, double endHeading,
                                                        Vector startDerivative, Vector endDerivative, Vector... knots) {
        return interpolate(Heading.interpolated(startHeading, endHeading), startDerivative, endDerivative, knots);
    }

    public static BezierSpline withHeadingInterpolation(double startHeading, double endHeading,
                                                        double turnFrom, double turnTo,
                                                        Vector startDerivative, Vector endDerivative, Vector... knots) {
        return interpolate(Heading.interpolated(startHeading, endHeading, turnFrom, turnTo), startDerivative, endDerivative, knots);
    }

    /**
     * A path whose heading turns from startHeading to endHeading (radians, clockwise positive) along
     * its whole length at a constant rate per cm, independent of the direction the path takes.
     */
    public static BezierSpline withHeadingInterpolation(double startHeading, double endHeading,
                                                        CubicBezierCurve... curves) {
        return new BezierSpline(Heading.interpolated(startHeading, endHeading), curves);
    }

    /**
     * As {@link #withHeadingInterpolation(double, double, CubicBezierCurve...)}, but the turn happens
     * only between the fractions turnFrom and turnTo of the path length (0..1), easing in and out so
     * the turning rate never jumps. The heading holds before and after that window.
     */
    public static BezierSpline withHeadingInterpolation(double startHeading, double endHeading,
                                                        double turnFrom, double turnTo,
                                                        CubicBezierCurve... curves) {
        return new BezierSpline(Heading.interpolated(startHeading, endHeading, turnFrom, turnTo), curves);
    }

    /** Turns the heading from start to end along [turnFrom, turnTo] of the length; clears a fixed target. */
    public void setHeadingInterpolation(double startHeading, double endHeading, double turnFrom, double turnTo) {
        if (!Double.isFinite(startHeading) || !Double.isFinite(endHeading))
            throw new IllegalArgumentException("Interpolated headings must be finite");
        if (!(turnFrom >= 0 && turnTo <= 1 && turnFrom < turnTo))
            throw new IllegalArgumentException("Need 0 <= turnFrom < turnTo <= 1");
        targetAngle = Double.POSITIVE_INFINITY;
        interpolationStart = startHeading;
        interpolationEnd = endHeading;
        this.turnFrom = turnFrom;
        this.turnTo = turnTo;
    }

    public void clearHeadingInterpolation() {
        interpolationStart = interpolationEnd = Double.NaN;
        turnFrom = 0;
        turnTo = 1;
    }

    public boolean hasHeadingInterpolation() {
        return !Double.isNaN(interpolationStart);
    }

    public double getInterpolationStart() { return interpolationStart; }
    public double getInterpolationEnd() { return interpolationEnd; }
    public double getTurnFrom() { return turnFrom; }
    public double getTurnTo() { return turnTo; }

    /** Progress of the turn at path parameter t: linear over the whole path, eased inside a window. */
    private double interpolatedHeading(double t) {
        double fraction = length <= 1e-9 ? Math.max(0, Math.min(1, t)) : getLengthAt(t) / length;
        double u = Math.max(0, Math.min(1, (fraction - turnFrom) / (turnTo - turnFrom)));
        // A full-length turn is exactly linear. A partial window uses a C2 ease so both turning
        // rate and angular acceleration reach zero at its edges without a power step.
        if (turnFrom > 0 || turnTo < 1) u = u * u * u * (10 + u * (-15 + 6 * u));
        return interpolationStart + Vector.wrapAngle(interpolationEnd - interpolationStart) * u;
    }

    /** Told about every spline built from curves, so a drive can plan it before it is needed. */
    public interface CreationListener {
        void splineCreated(BezierSpline spline);
    }

    private static volatile CreationListener creationListener;

    /** @return the listener it replaces, or null */
    public static synchronized CreationListener setCreationListener(CreationListener listener) {
        CreationListener previous = creationListener;
        creationListener = listener;
        return previous;
    }

    /** Release only this owner; stopping an older drive must not clear a newer drive's listener. */
    public static synchronized void clearCreationListener(CreationListener owner) {
        if (creationListener == owner) creationListener = null;
    }

    private static void announceCreated(BezierSpline spline) {
        CreationListener listener = creationListener;
        if (listener != null) listener.splineCreated(spline);
    }

    /**
     * The same geometry and declared heading in a separate object for independent planning.
     */
    public BezierSpline copy() {
        BezierSpline copy = new BezierSpline();
        for (CubicBezierCurve curve : curves) {
            CubicBezierCurve segment = new CubicBezierCurve(copyPoint(curve.getP0()),
                    copyPoint(curve.getP1()), copyPoint(curve.getP2()), copyPoint(curve.getP3()),
                    curve.getTargetAngle());
            segment.firstAngle = curve.firstAngle;
            copy.curves.add(segment);
        }
        copy.tangentType = tangentType;
        copy.targetAngle = targetAngle;
        copy.firstAngle = firstAngle;
        copy.interpolationStart = interpolationStart;
        copy.interpolationEnd = interpolationEnd;
        copy.turnFrom = turnFrom;
        copy.turnTo = turnTo;
        copy.computeLength();
        return copy;
    }

    private static Vector copyPoint(Vector point) {
        return new Vector(point.getX(), point.getY());
    }

    /** Whether a cached path still has the same control points and segment heading choices. */
    public boolean hasSameGeometry(BezierSpline other) {
        if (curves.size() != other.curves.size()) return false;
        for (int i = 0; i < curves.size(); i++) {
            CubicBezierCurve a = curves.get(i), b = other.curves.get(i);
            if (Double.compare(a.getTargetAngle(), b.getTargetAngle()) != 0
                    || !samePoint(a.getP0(), b.getP0()) || !samePoint(a.getP1(), b.getP1())
                    || !samePoint(a.getP2(), b.getP2()) || !samePoint(a.getP3(), b.getP3()))
                return false;
        }
        return true;
    }

    private static boolean samePoint(Vector a, Vector b) {
        return Double.compare(a.getX(), b.getX()) == 0 && Double.compare(a.getY(), b.getY()) == 0;
    }

    public int getCurveCount() {
        return curves.size();
    }

    public void addCurve(CubicBezierCurve curve) {
        this.curves.add(curve);
    }

    public Vector calculate(double t) {
        int segmentCount = curves.size();
        double segmentLength = 1.0 / segmentCount;
        int segmentIndex = Math.min((int) (t / segmentLength), segmentCount - 1);
        double localT = (t - segmentIndex * segmentLength) / segmentLength;

        return curves.get(segmentIndex).calculate(localT);
    }

    public Vector firstDerivative(double t) {
        int segmentCount = curves.size();
        double segmentLength = 1.0 / segmentCount;
        int segmentIndex = Math.min((int) (t / segmentLength), segmentCount - 1);
        double localT = (t - segmentIndex * segmentLength) / segmentLength;

        return curves.get(segmentIndex).firstDerivative(localT).scalarMultiply(segmentCount);
    }

    public Vector secondDerivative(double t) {
        int segmentCount = curves.size();
        double segmentLength = 1.0 / segmentCount;
        int segmentIndex = Math.min((int) (t / segmentLength), segmentCount - 1);
        double localT = (t - segmentIndex * segmentLength) / segmentLength;

        return curves.get(segmentIndex).secondDerivative(localT).scalarMultiply(segmentCount * segmentCount);
    }

    private int getSegmentIndex(double t) {
        int segmentCount = curves.size();
        double segmentLength = 1.0 / segmentCount;
        return Math.min((int) (t / segmentLength), segmentCount - 1);
    }

    public double slope(double t) {
        Vector dt = firstDerivative(t);
        return dt.getY() / dt.getX();
    }

    public double heading(double t) {
        if (targetAngle == Double.POSITIVE_INFINITY && hasHeadingInterpolation()) return interpolatedHeading(t);
        double scaled = Math.max(0, Math.min(1, t)) * curves.size();
        int i = Math.min((int) scaled, curves.size() - 1);
        return segmentHeading(i, scaled - i);
    }

    private double segmentHeading(int i, double localT) {
        if (targetAngle != Double.POSITIVE_INFINITY) return targetAngle;
        double segmentTarget = curves.get(i).getTargetAngle();
        if (segmentTarget != Double.POSITIVE_INFINITY) return segmentTarget;
        return firstAngle - (curves.get(i).firstDerivative(localT).getRelativeHeading()
                - curves.get(0).firstDerivative(0).getRelativeHeading());
    }

    @Override
    public double getTargetAngle() {
        return targetAngle;
    }

    @Override
    public void setTargetHeading(double angle) {
        targetAngle = angle;
        // A fixed target replaces an interpolation; tangential (infinity) keeps whatever is configured.
        if (angle != Double.POSITIVE_INFINITY) clearHeadingInterpolation();
    }

    public double curvatureOfThePath(double t) {
        Vector derivative = firstDerivative(t);
        Vector secondDerivative = secondDerivative(t);

        if (derivative.getMagnitude() == 0) return 0;
        return (Vector.crossProduct(derivative, secondDerivative)) / Math.pow(derivative.getMagnitude(), 3);
    }

    public Vector pathNormalVect(double t) {
        double curr = firstDerivative(t).getRelativeHeading();
        double deltaCurr = firstDerivative(t + 1.00 / resolution).getRelativeHeading();

        return Vector.polar(1, deltaCurr - curr);
    }

    @Override
    public double findClosestPoint(Vector point, double lastT) {
        double minT = -1;
        double minDist = Double.POSITIVE_INFINITY;
        for (double i = lastT * resolution; i <= resolution; i++) {
            double t = (i / (double) resolution);
            double dist = calculateMinimizationFunction(t, point);
            if (dist < minDist) {
                minDist = dist;
                minT = t;
            }
        }
        if (calculateMinimizationFunction(lastT - (double) 1 / resolution, point) <= minDist) {
            double N = (lastT - (double) 1 / resolution) * resolution;
            for (double i = 0; i <= N; i++) {
                double t = (i / (double) resolution);
                double dist = calculateMinimizationFunction(t, point);
                if (dist < minDist) {
                    minDist = dist;
                    minT = t;
                }
            }
        }
        if (minT == -1)
            minT = 1;
        return minT;
    }

    @Override
    public double findClosestPoint(Vector point) {
        double p = 0;
        double u = 1;
        int step = 0;
        while (step <= searchStepLimit_BinarySearch) {
            double m = (p + u) / 2.0;
            double left = (p + m) / 2.0;
            double right = (u + m) / 2.0;
            if (calculateMinimizationFunction(left, point) <= calculateMinimizationFunction(right, point)) {
                u = m;
            } else {
                p = m;
            }
            step++;
        }
        return p;
    }


    @Override
    public double getLengthAt(double t) {
        t = Math.max(0, Math.min(1, t));
        double scaledIndex = t * resolution;
        int index = (int) Math.floor(scaledIndex);
        if (index >= lengthArray.size() - 1) return lengthArray.get(lengthArray.size() - 1);
        double fractionalPart = scaledIndex - index;
        double nextIndexLength = lengthArray.get(index + 1);
        double currentIndexLength = lengthArray.get(index);

        return currentIndexLength + (nextIndexLength - currentIndexLength) * fractionalPart;
    }

    @Override
    public double getTAtLength(double targetLength) {
        if (targetLength <= 0 || length <= 0) return 0;
        if (targetLength >= length) return 1;

        int low = 0;
        int high = lengthArray.size() - 1;
        while (low < high) {
            int mid = (low + high) / 2;
            if (lengthArray.get(mid) < targetLength) low = mid + 1;
            else high = mid;
        }

        int right = Math.max(1, low);
        int left = right - 1;
        double span = lengthArray.get(right) - lengthArray.get(left);
        double alpha = span <= 1e-9 ? 0 : (targetLength - lengthArray.get(left)) / span;
        return Math.min(1.0, (left + alpha) / (double) resolution);
    }

    private void computeLength() {
        lengthArray.clear();
        length = 0;
        double dt = 1.0 / (double) resolution;
        for (int i = 0; i <= resolution; i++) {
            double t = i * dt;
            Vector currentPoint = calculate(t);
            dashboardDrawingPoints[1][i] = -currentPoint.getX() / 2.54;
            dashboardDrawingPoints[0][i] = currentPoint.getY() / 2.54;

            lengthArray.add(length);
            if (i < resolution) length += calculate((i + 1) * dt).subtract(currentPoint).getMagnitude();
        }
    }

    @Override
    public double getLength() {
        return length;
    }

    @Override
    public void setFirstHeading(double angle) {
        this.firstAngle = angle;
    }

    @Override
    public boolean isClockWiseCurvature(double lastT, double currentT, Vector velocity) {
        Vector p1 = calculate(lastT);
        Vector p2 = calculate(currentT);
        Vector diff = p2.subtract(p1);
        return Vector.crossProduct(diff, velocity) < 0; // Clockwise if cross product is negative
    }


    private double calculateMinimizationFunction(double t, Vector pose) {
        return calculate(t).subtract(pose).getMagnitude();
    }

    @Override
    public double[][] getDashboardDrawingPoints() {
        return dashboardDrawingPoints;
    }
}
