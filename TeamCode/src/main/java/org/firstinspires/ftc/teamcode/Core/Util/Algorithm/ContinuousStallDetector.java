package org.firstinspires.ftc.teamcode.Core.Util.Algorithm;

/** A stall requires uninterrupted standstill; motion in ANY direction resets the interval. */
public final class ContinuousStallDetector {
    private double stoppedSince = Double.NaN;

    public void reset() { stoppedSince = Double.NaN; }

    /**
     * Leaves out an interval without trustworthy observations (e.g. a brake hold on invalid odometry):
     * the standstill clock pauses rather than restarting, so glitches can neither make a moving robot
     * look stuck nor, when they repeat, keep a genuinely stuck robot from ever being detected.
     */
    public void excludeInterval(double seconds) {
        if (Double.isFinite(stoppedSince) && Double.isFinite(seconds) && seconds > 0) stoppedSince += seconds;
    }

    public boolean update(double now, boolean commanded, double speed, double omega,
                          double speedThreshold, double omegaThreshold, double timeout) {
        if (!Double.isFinite(now) || !commanded || !Double.isFinite(speed) || !Double.isFinite(omega)
                || Math.abs(speed) > speedThreshold || Math.abs(omega) > omegaThreshold) {
            reset();
            return false;
        }
        if (Double.isNaN(stoppedSince) || now < stoppedSince) stoppedSince = now;
        return now - stoppedSince >= Math.max(.1, timeout);
    }
}
