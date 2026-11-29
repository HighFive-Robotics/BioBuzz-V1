package org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Localizer;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.pinPointName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.GoToPointConstants.forwardDeceleration;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.GoToPointConstants.lateralDeceleration;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.GoToPointConstants.shouldUsePhysicalBraking;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.xPodOffsetInMM;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.yPodOffsetInMM;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.shouldReverseForwardEncoder;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.shouldReverseHeading;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.shouldReverseLateralEncoder;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.LocalizerConstants.typeOfEncoders;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.LowPassFilter;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

public class PinPointLocalizer implements Localizer {
    public GoBildaPinpointDriver odo;
    Telemetry telemetry;
    Pose currentPosition, predictedPose, lastPosition;
    Vector velocityVectorRaw = new Vector(0, 0, 0);
    Vector glideVector = new Vector(0, 0, 0), lastVelocityVector = new Vector(0, 0, 0);
    LowPassFilter xVelocityFilter = new LowPassFilter(0.8, 0), yVelocityFilter = new LowPassFilter(0.8, 0);
    private long lastVelocitySampleNanos;
    private boolean sampleValid = true;

    public PinPointLocalizer(HardwareMap hardwareMap, Pose startPose) {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, pinPointName);

        configure();
        odo.resetPosAndIMU();
        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        odo.setPosition(toPinpointFrame(startPose));
        currentPosition = startPose;
        lastPosition = startPose;
        predictedPose = startPose;
    }

    /**
     * Continues from the pose the Pinpoint already holds, without resetting it. The Pinpoint keeps
     * integrating odometry between OpModes while the robot stays powered, so building TeleOp with this
     * constructor picks up exactly where the autonomous left the robot (including any pushes in between).
     * <p>
     * Only valid if the robot was NOT power-cycled since the pose was set: after a power-up the Pinpoint
     * starts again at (0, 0, 0). If no valid sample arrives within ~0.5 s, the estimate starts at
     * (0, 0, 0) and isSampleValid() stays false until the device reports READY.
     */
    public PinPointLocalizer(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        odo = hardwareMap.get(GoBildaPinpointDriver.class, pinPointName);
        configure();//same values as before, rewriting them does not move the stored pose

        Pose keptPose = new Pose();
        sampleValid = false;
        for (int attempt = 0; attempt < 25 && !sampleValid; attempt++) {
            odo.update();
            Pose sample = fromPinpointFrame(odo.getPosition());
            sampleValid = isValidSample(sample, getRawVelocity());
            if (sampleValid) keptPose = sample;
            else try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        currentPosition = keptPose;
        lastPosition = keptPose;
        predictedPose = keptPose;
    }

    public PinPointLocalizer(HardwareMap hardwareMap, Pose startPose, Telemetry telemetry) {
        this.telemetry = telemetry;
        odo = hardwareMap.get(GoBildaPinpointDriver.class, pinPointName);

        configure();
        odo.resetPosAndIMU();
        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        odo.setPosition(toPinpointFrame(startPose));

        currentPosition = startPose;
        lastPosition = startPose;
        predictedPose = startPose;
    }

    @Override
    public void update() {
        if (shouldUsePhysicalBraking)
            if (lateralDeceleration == 0 || forwardDeceleration == 0)
                throw new RuntimeException("Change xDeceleration and yDeceleration from 0");
        odo.update();
        Pose sample = fromPinpointFrame(odo.getPosition());
        Vector velocity = getRawVelocity();
        // Only a finite packet from a READY device counts. A failed I2C read comes back from the SDK as
        // an all-zero buffer: finite numbers that decode to pose (0, 0, 0) with status NOT_READY, and a
        // reset or recalibrating device reports NOT_READY/CALIBRATING with a restarted pose.
        sampleValid = isValidSample(sample, velocity);
        // An invalid sample changes nothing: the estimates, filters and velocity clock keep the last
        // good state, and a closed-loop caller sees isSampleValid() == false.
        if (!sampleValid) return;

        long sampleNanos = System.nanoTime();
        double sampleDt = lastVelocitySampleNanos == 0 ? .02 : Math.max(1e-6, (sampleNanos - lastVelocitySampleNanos) * 1e-9);
        lastVelocitySampleNanos = sampleNanos;
        currentPosition = sample;
        velocityVectorRaw = new Vector(xVelocityFilter.getValue(velocity.getX(), sampleDt, .02),
                yVelocityFilter.getValue(velocity.getY(), sampleDt, .02), velocity.getHeading());
        glideVector = glideFor(velocityVectorRaw, currentPosition.getHeading(AngleUnit.RADIANS));
        predictedPose = currentPosition.add(glideVector.toPose());
        lastPosition = currentPosition;
        lastVelocityVector = velocityVectorRaw;
    }

    /**
     * False when the latest odometry sample was invalid: a non-finite position, heading or velocity, or
     * any device status other than READY (not ready, calibrating, missing pod, IMU runaway, or the
     * all-zero data the SDK substitutes for a failed read). The public estimates then keep their last
     * good values, which is fine for telemetry but not for closed-loop driving, so a follower must
     * check this. Before the first read it is true: the estimates are the configured start pose.
     */
    public boolean isSampleValid() {
        return sampleValid;
    }

    private boolean isValidSample(Pose sample, Vector velocity) {
        return odo.isLastSampleValid() && isFinite(sample) && isFinite(velocity)
                && odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** Pod geometry and directions only; never touches the stored pose or the IMU. */
    private void configure() {
        odo.setOffsets(xPodOffsetInMM, yPodOffsetInMM);//X pod offset = sideways(left+), Y pod offset = forward(forward+), see the GoBildaPinpointDriver.setOffsets docs
        odo.setEncoderResolution(typeOfEncoders);
        odo.setEncoderDirections(shouldReverseForwardEncoder ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD, shouldReverseLateralEncoder ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);//TODO
    }

    private static boolean isFinite(Pose p) {
        return p != null && Double.isFinite(p.getX(DistanceUnit.CM)) && Double.isFinite(p.getY(DistanceUnit.CM))
                && Double.isFinite(p.getHeading(AngleUnit.RADIANS));
    }

    private static boolean isFinite(Vector v) {
        return v != null && Double.isFinite(v.getX()) && Double.isFinite(v.getY()) && Double.isFinite(v.getHeading());
    }

    public Pose getLastPosition() {
        return lastPosition;
    }

    @Override
    public Vector getVelocity() {
        return velocityVectorRaw;
    }

    @Override
    public Pose getPoseEstimate() {
        return currentPosition;
    }

    @Override
    public Pose getPredictedPoseEstimate() {
        return predictedPose;
    }

    @Override
    public void resetPosition(Pose startPose) {
        odo.resetPosAndIMU();
        try {
            Thread.sleep(400);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        odo.setPosition(toPinpointFrame(startPose));

        currentPosition = startPose;
        predictedPose = startPose;
        xVelocityFilter.resetFilter(0);
        yVelocityFilter.resetFilter(0);
        lastVelocitySampleNanos = 0;
        velocityVectorRaw = new Vector(0, 0, 0);
        lastVelocityVector = new Vector(0, 0, 0);
        lastPosition = startPose;
    }

    @Override
    public void updateOnlyImu() {
        odo.update(GoBildaPinpointDriver.readData.ONLY_UPDATE_HEADING);
        //the Pinpoint heading is CCW positive, SPEEDI headings are CW positive
        double angle = angleWrapper(odo.getHeading() * headingSign());
        currentPosition = new Pose(0, 0, DistanceUnit.CM, angle, AngleUnit.RADIANS);
    }

    /**
     * Converts from the Pinpoint frame (x forward, y left, heading CCW positive) to the SPEEDI
     * frame (x right, y forward, heading CW positive)
     */
    private static Pose fromPinpointFrame(Pose2D pinpointPose) {
        Pose rotated = new Pose(pinpointPose).rotateFieldCoordinate(-Math.PI / 2);
        rotated.setHeading(rotated.getHeading(AngleUnit.RADIANS) * headingSign(), AngleUnit.RADIANS);
        return rotated;
    }

    private static Pose2D toPinpointFrame(Pose speediPose) {
        Pose rotated = speediPose.rotateFieldCoordinate(Math.PI / 2);
        rotated.setHeading(speediPose.getHeading(AngleUnit.RADIANS) * headingSign(), AngleUnit.RADIANS);
        return rotated.toPose2D();
    }

    @Override
    public Vector getGlideVector() {
        return glideVector;
    }

    @Override
    public Vector getRawVelocity() {
        return new Vector(-odo.getVelY() / 10.0, odo.getVelX() / 10.0, odo.getHeadingVelocity() * headingSign());
    }

    private static double headingSign() {
        return shouldReverseHeading ? -1.0 : 1.0;
    }

    /**
     * How far the robot will still slide before it stops, in the FIELD frame.
     * <p>
     * lateralDeceleration and forwardDeceleration describe how the ROBOT brakes sideways and
     * forwards, so the velocity is rotated into the robot frame before they are applied and the
     * resulting glide is rotated back. Applying them straight to the field components would only be
     * correct at heading 0 and would silently swap the two constants at 90 degrees.
     */
    private static Vector glideFor(Vector fieldVelocity, double heading) {
        Vector robotVelocity = fieldVelocity.rotate(heading);
        Vector robotGlide = new Vector(
                Math.signum(robotVelocity.getX()) * robotVelocity.getX() * robotVelocity.getX() / (2.0 * lateralDeceleration),
                Math.signum(robotVelocity.getY()) * robotVelocity.getY() * robotVelocity.getY() / (2.0 * forwardDeceleration),
                0);
        return robotGlide.rotate(-heading);
    }

    @Override
    public double getParallelEncPosRaw() {
        return odo.getEncoderX();
    }

    @Override
    public double getPerpendicularEncPosRaw() {
        return odo.getEncoderY();
    }

    private double angleWrapper(double angle) {
        angle %= (2.0 * Math.PI);
        if (angle > Math.PI) angle -= 2.0 * Math.PI;
        if (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
