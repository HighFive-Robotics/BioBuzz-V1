package org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

/** One geometric path and one clock for the entire chain, so downstream braking is planned early. */
public final class SplineChain implements Spline {
    private final Spline[] parts;
    private final double[] lengths;

    public SplineChain(Spline... splines) {
        if (splines == null || splines.length == 0) throw new IllegalArgumentException("Empty spline chain");
        parts = splines.clone();
        lengths = new double[parts.length + 1];
        for (int i = 0; i < parts.length; i++) {
            if (parts[i] == null || !(parts[i].getLength() > 1e-6))
                throw new IllegalArgumentException("Chain segments must have nonzero length");
            if (i > 0) {
                if (parts[i - 1].calculate(1).subtract(parts[i].calculate(0)).getMagnitude() > 1e-5)
                    throw new IllegalArgumentException("Chain segments must meet at the same position");
                if (Math.abs(Vector.wrapAngle(parts[i].heading(0) - parts[i - 1].heading(1))) > 1e-5)
                    throw new IllegalArgumentException("Discontinuous heading: add a stationary turn or a continuous heading path before chaining");
            }
            lengths[i + 1] = lengths[i] + parts[i].getLength();
        }
        getMandatoryStops(); // Validate interior joins before any motion starts.
    }

    @Override
    public SplineChain copy() {
        Spline[] copies = new Spline[parts.length];
        for (int i = 0; i < parts.length; i++) copies[i] = parts[i].copy();
        return new SplineChain(copies);
    }

    double endpointHeadingRate(boolean end) {
        return BezierSpline.endpointHeadingRate(parts[end ? parts.length - 1 : 0], end);
    }

    private int index(double t) { return Math.min(parts.length - 1, (int) (Math.max(0, Math.min(1, t)) * parts.length)); }
    private double local(double t, int i) { return Math.max(0, Math.min(1, t * parts.length - i)); }
    public Vector calculate(double t) { int i = index(t); return parts[i].calculate(local(t, i)); }
    public Vector firstDerivative(double t) { int i = index(t); return parts[i].firstDerivative(local(t, i)).scalarMultiply(parts.length); }
    public Vector secondDerivative(double t) { int i = index(t); return parts[i].secondDerivative(local(t, i)).scalarMultiply(parts.length * parts.length); }
    public double curvatureOfThePath(double t) { int i = index(t); return parts[i].curvatureOfThePath(local(t, i)); }
    public Vector pathNormalVect(double t) { int i = index(t); return parts[i].pathNormalVect(local(t, i)); }
    public double heading(double t) { int i = index(t); return parts[i].heading(local(t, i)); }
    public double getLength() { return lengths[parts.length]; }
    public double getLengthAt(double t) { int i = index(t); return lengths[i] + parts[i].getLengthAt(local(t, i)); }
    public double getTAtLength(double s) {
        s = Math.max(0, Math.min(getLength(), s));
        int i = 0;
        while (i < parts.length - 1 && s >= lengths[i + 1]) i++;
        return (i + parts[i].getTAtLength(s - lengths[i])) / parts.length;
    }
    public double[] getMandatoryStops() {
        List<Double> stops = new ArrayList<>();
        for (int i = 0; i < parts.length; i++) {
            for (double s : parts[i].getMandatoryStops()) stops.add(lengths[i] + s);
            if (i > 0 && BezierSpline.requiresStopBetween(parts[i - 1], parts[i])) stops.add(lengths[i]);
        }
        // A part's internal stops come after its entrance stop along the chain: sort, and merge a stop
        // reported both at a join and by the part itself.
        java.util.Collections.sort(stops);
        List<Double> merged = new ArrayList<>();
        for (double s : stops)
            if (merged.isEmpty() || s - merged.get(merged.size() - 1) > 1e-9) merged.add(s);
        double[] result = new double[merged.size()];
        for (int i = 0; i < result.length; i++) result[i] = merged.get(i);
        return result;
    }
    public double findClosestPoint(Vector p, double lastT) { return findClosestPoint(p); }
    public double findClosestPoint(Vector p) {
        double best = 0, distance = Double.POSITIVE_INFINITY;
        for (int i = 0; i < parts.length; i++) {
            double t = parts[i].findClosestPoint(p), d = parts[i].calculate(t).subtract(p).getMagnitude();
            if (d < distance) { distance = d; best = (i + t) / parts.length; }
        }
        return best;
    }
    public void setFirstHeading(double angle) {
        for (Spline part : parts) { part.setFirstHeading(angle); angle = part.heading(1); }
    }
    public void setTargetHeading(double angle) { for (Spline part : parts) part.setTargetHeading(angle); }
    public double getTargetAngle() { return parts[parts.length - 1].getTargetAngle(); }
    public boolean isClockWiseCurvature(double a, double b, Vector velocity) {
        return Vector.crossProduct(calculate(b).subtract(calculate(a)), velocity) < 0;
    }
    public double[][] getDashboardDrawingPoints() {
        int count = 0;
        for (Spline part : parts) count += part.getDashboardDrawingPoints()[0].length;
        double[][] points = new double[2][count];
        int offset = 0;
        for (Spline part : parts) {
            double[][] p = part.getDashboardDrawingPoints();
            for (int axis = 0; axis < 2; axis++) System.arraycopy(p[axis], 0, points[axis], offset, p[axis].length);
            offset += p[0].length;
        }
        return points;
    }
}
