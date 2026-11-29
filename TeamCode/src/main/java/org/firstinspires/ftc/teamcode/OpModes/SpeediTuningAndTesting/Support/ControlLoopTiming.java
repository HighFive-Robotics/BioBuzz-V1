package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support;

/** Monotonic deadline scheduling with measured dt; late cycles never replay stale control ticks. */
public final class ControlLoopTiming {
    private final long periodNanos;
    private long deadline, lastStart, start, intervals, skipped, overruns;
    private boolean started;
    private double totalSeconds, maxInterval, maxWork, lastDt;

    public ControlLoopTiming(double hz) {
        if (!Double.isFinite(hz) || hz < 60 || hz > 100) throw new IllegalArgumentException("Control rate must be 60–100 Hz");
        periodNanos = Math.round(1e9 / hz);
        lastDt = periodNanos * 1e-9;
    }

    public double begin(long now) {
        if (!started) { started = true; deadline = now + periodNanos; }
        else {
            lastDt = (now - lastStart) * 1e-9;
            if (lastDt <= 0) throw new IllegalArgumentException("Control clock must advance");
            totalSeconds += lastDt; intervals++;
            maxInterval = Math.max(maxInterval, lastDt);
            long late = now - deadline;
            if (late >= periodNanos) { skipped += late / periodNanos; deadline = now + periodNanos; }
            else deadline += periodNanos;
        }
        start = lastStart = now;
        return lastDt;
    }

    public void complete(long now) {
        double work = (now - start) * 1e-9;
        maxWork = Math.max(maxWork, work);
        if (now - start > periodNanos) overruns++;
    }

    public long remainingNanos(long now) { return Math.max(0, deadline - now); }
    public double achievedHz() { return totalSeconds > 0 ? intervals / totalSeconds : 0; }
    public double maxIntervalSeconds() { return maxInterval; }
    public double maxWorkSeconds() { return maxWork; }
    public long skippedTicks() { return skipped; }
    public long overruns() { return overruns; }
}
