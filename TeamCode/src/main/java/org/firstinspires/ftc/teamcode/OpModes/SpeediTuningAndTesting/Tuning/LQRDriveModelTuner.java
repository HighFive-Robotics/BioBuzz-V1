package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DRIVE_REFERENCE_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.minPowerToOvercomeKineticFriction;

import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.DrivePhysics;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.DriveModelFit;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.ControlLoopTiming;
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

/**
 * Measures the feedforward drive model used by the LQR spline follower:
 * powerAt13V = kS * sign(v) + kV * v + kA * a, using measured battery voltage under load.
 * <p>
 * Place the robot in the MIDDLE of a clear area: runs alternate direction and are capped at
 * maxRunDistance; leave additional space for braking. The displayed model maximum velocity is
 * an extrapolation, not a measured safe speed. Both directions are tested at each power level.
 * Run all three axes (0 = forward, 1 = strafe, 2 = heading), accept only validated fits, copy the
 * gains, set LQRSplineConstants.modelReferenceVoltage to 13, and recompute the LQR gains.
 * Acceleration suggestions are observed peaks and still require repeatability/grip validation.
 */
@Config
@Disabled
@TeleOp(name = "LQR Drive Model Tuner")
public class LQRDriveModelTuner extends LinearOpMode {
    public static int axis = 0;
    public static double minPower = minPowerToOvercomeKineticFriction;
    public static double maxPower = 1;
    public static double powerStep = 0.15;
    public static double runSeconds = 0.75;
    public static double maxRunDistance = 100;//cm, a run ends early if the robot travels this far
    public static double settleSeconds = 0.55;
    public static double sampleDelaySeconds = 0.08;
    public static double controlHz = 80;//60–100, sampled at opmode start
    public static double modelSamplePeriodSeconds = 0;//0 samples every control tick; windows use measured elapsed time
    public static double measurementWindowSeconds = 0.1;
    public static double velocityFilterAlpha = 0.65;
    public static double minVelocityForFit = 8.0;
    public static double minAngularVelocityForFit = 0.3;
    public static double headingVelocityCheckTolerance = 0.75;

    private SpeediDrive drive;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime totalTimer = new ElapsedTime();

    private int phase = 0;
    private int direction = 1;
    private double currentPower;
    private Pose runStartPose = new Pose();
    private double lastTime;
    private double filteredVelocity;
    private double velocity;
    private double acceleration;
    private double maxVelocity;
    private double maxAcceleration;
    private double maxDeceleration;
    private double lastCommand = Double.NaN;
    private double windowTime;
    private double windowPower;
    private double windowSign;
    private double windowVelocity;
    private double windowStartVelocity;
    private double windowStartHeading;
    private double headingVelocityFromPose;
    private int headingVelocityChecks;
    private int headingVelocityMismatches;
    private int headingDirectionChecks;
    private int headingDirectionMismatches;

    private final DriveModelFit modelFit = new DriveModelFit();
    private int samples;
    private static final double REFERENCE_VOLTAGE = DRIVE_REFERENCE_VOLTAGE;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        ControlLoopTiming loopTiming = new ControlLoopTiming(controlHz);
        long nextTelemetry = 0;
        drive = new SpeediDrive(hardwareMap, new Pose(), telemetry, true, true);
        drive.setRunMode(SpeediDrive.RunMode.MANUAL);

        telemetry.addLine("axis 0=forward, 1=strafe, 2=heading");
        telemetry.addLine("Place the robot in the middle of a clear area, runs alternate direction");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        currentPower = minPower;
        phaseTimer.reset();
        totalTimer.reset();
        lastTime = totalTimer.seconds();
        filteredVelocity = axisVelocity();
        velocity = filteredVelocity;
        resetWindow();

        try {
        while (opModeIsActive()) {
            double measuredDt = loopTiming.begin(System.nanoTime());
            double command = commandForPhase();
            applyCommand(command);
            drive.update(measuredDt);
            updateModel(command);
            long now = System.nanoTime();
            if (now >= nextTelemetry) {
                nextTelemetry = now + 100_000_000L;
                telemetry.addData("Achieved control Hz", loopTiming.achievedHz());
                telemetry.addData("Skipped ticks", loopTiming.skippedTicks());
                sendTelemetry(command);
            }
            loopTiming.complete(System.nanoTime());
            long wait = loopTiming.remainingNanos(System.nanoTime());
            if (wait > 0) Thread.sleep(wait / 1_000_000L, (int) (wait % 1_000_000L));
        }
        } finally { drive.stop(); }
    }

    private double commandForPhase() {
        if (phase == 2) return 0;

        if (phase == 0) {
            if (phaseTimer.seconds() >= settleSeconds) {
                runStartPose = drive.getCurrentPos();
                phase = 1;
                phaseTimer.reset();
            }
            return 0;
        }

        boolean outOfRoom = axis != 2 && drive.getCurrentPos().distanceTo(runStartPose, DistanceUnit.CM) >= maxRunDistance;
        if (phaseTimer.seconds() >= runSeconds || outOfRoom) {
            if (direction > 0) {
                direction = -1; // Test the SAME amplitude in both directions.
                phase = 0;
            } else if (currentPower >= maxPower - 1e-9) {
                phase = 2;
            } else {
                direction = 1;
                currentPower = Math.min(maxPower, currentPower + powerStep);
                phase = 0;
            }
            phaseTimer.reset();
            return 0;
        }

        return currentPower * direction;
    }

    private void updateModel(double command) {
        double now = totalTimer.seconds();
        double dt = now - lastTime;
        if (dt < Math.max(modelSamplePeriodSeconds, 1e-4)) return;

        double rawVelocity = axisVelocity();
        // Preserve the original 20ms response even when sampling at 60–100Hz or after a late tick.
        double baseAlpha = Math.max(0, Math.min(1, velocityFilterAlpha));
        double alpha = baseAlpha >= 1 ? 1 : -Math.expm1(Math.log1p(-baseAlpha) * dt / .02);
        filteredVelocity = filteredVelocity + alpha * (rawVelocity - filteredVelocity);
        velocity = filteredVelocity;
        lastTime = now;

        if (Double.compare(command, lastCommand) != 0) {
            lastCommand = command;
            acceleration = 0;
            resetWindow();
            return;
        }

        windowTime += dt;
        double measuredVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        windowPower += DrivePhysics.normalizedPower(command, measuredVoltage, REFERENCE_VOLTAGE) * dt;
        windowSign += Math.signum(velocity) * dt;
        windowVelocity += velocity * dt;
        if (windowTime < Math.max(measurementWindowSeconds, modelSamplePeriodSeconds)) return;

        double averageVelocity = windowVelocity / windowTime;
        double deltaVelocity = velocity - windowStartVelocity;
        acceleration = deltaVelocity / windowTime;
        double fitThreshold = axis == 2 ? minAngularVelocityForFit : minVelocityForFit;

        if (axis == 2) {
            headingVelocityFromPose = Vector.wrapAngle(drive.getCurrentPos().getHeading(AngleUnit.RADIANS) - windowStartHeading) / windowTime;
            if (Math.max(Math.abs(averageVelocity), Math.abs(headingVelocityFromPose)) >= fitThreshold) {
                headingVelocityChecks++;
                if (Math.abs(averageVelocity - headingVelocityFromPose) > Math.max(headingVelocityCheckTolerance, Math.abs(headingVelocityFromPose) * 0.2))
                    headingVelocityMismatches++;
            }
            if (command != 0 && phase == 1 && phaseTimer.seconds() >= sampleDelaySeconds && Math.abs(averageVelocity) >= fitThreshold) {
                headingDirectionChecks++;
                if (Math.signum(command) != Math.signum(averageVelocity)) headingDirectionMismatches++;
            }
        }

        if (command != 0) {
            maxVelocity = Math.max(maxVelocity, Math.abs(averageVelocity));
            if (Math.signum(averageVelocity) == Math.signum(command) && Math.signum(acceleration) == Math.signum(command))
                maxAcceleration = Math.max(maxAcceleration, Math.abs(acceleration));
        }
        if (command == 0 && Math.abs(averageVelocity) >= fitThreshold && Math.signum(acceleration) != Math.signum(averageVelocity)) {
            maxDeceleration = Math.max(maxDeceleration, Math.abs(acceleration));
        }

        //only fit while actually moving: near v=0 the friction sign is undefined and would bias kS
        if (phase == 1 && phaseTimer.seconds() >= sampleDelaySeconds && Math.abs(averageVelocity) >= fitThreshold) {
            modelFit.add(windowPower / windowTime, windowSign / windowTime,
                    windowVelocity / windowTime, deltaVelocity / windowTime);
            samples++;
        }
        resetWindow();
    }

    private void resetWindow() {
        windowTime = 0;
        windowPower = 0;
        windowSign = 0;
        windowVelocity = 0;
        windowStartVelocity = velocity;
        windowStartHeading = drive.getCurrentPos().getHeading(AngleUnit.RADIANS);
    }

    private double axisVelocity() {
        Vector fieldVelocity = drive.localizer.getVelocity();
        if (axis == 2) return fieldVelocity.getHeading();

        Pose pose = drive.localizer.getPoseEstimate();
        Vector robotVelocity = fieldVelocity.rotate(pose.getHeading(AngleUnit.RADIANS));
        return axis == 1 ? robotVelocity.getX() : robotVelocity.getY();
    }

    private void applyCommand(double power) {
        if (axis == 2) {
            //a positive heading command turns CW and the measured omega is CW positive, so the
            //fitted headingKS/KV/KA come out positive. Do not negate this.
            drive.motors.setMotorPowerForced(new Vector(0, 0, power));
        } else if (axis == 1) {
            drive.motors.setMotorPowerForced(new Vector(power, 0, 0));
        } else {
            drive.motors.setMotorPowerForced(new Vector(0, power, 0));
        }
    }

    private String axisName() {
        if (axis == 2) return "heading";
        if (axis == 1) return "strafe";
        return "forward";
    }

    private String phaseName() {
        if (phase == 2) return "done";
        if (phase == 1) return "running";
        return "settling";
    }

    private void sendTelemetry(double command) {
        DriveModelFit.Result fit = modelFit.solve();
        double[] model = fit.gains;
        telemetry.addData("Axis", axisName());
        telemetry.addData("Phase", phaseName());
        telemetry.addData("Command power", command);
        telemetry.addData("Current test power", currentPower);
        telemetry.addData("Velocity", velocity);
        telemetry.addData("Acceleration", acceleration);
        telemetry.addData("Samples", samples);
        telemetry.addData("Model validation", fit.status);
        telemetry.addData("Held-out power RMSE (13V equivalent)", fit.rmse);
        telemetry.addData("Held-out relative error", fit.relativeError);
        telemetry.addData("modelReferenceVoltage (after ALL axes are recalibrated)", REFERENCE_VOLTAGE);
        telemetry.addLine(fit.valid ? "Copy this axis's normalized KS/KV/KA, then recompute LQR gains" : "Do not copy this fit yet");
        telemetry.addData("kS", model[0]);
        telemetry.addData("kV", model[1]);
        telemetry.addData("kA", model[2]);
        telemetry.addLine("--- suggestions ---");
        telemetry.addData("Model max velocity at 13V (unvalidated extrapolation)", model[1] > 1e-9 ? (1.0 - model[0]) / model[1] : 0);
        telemetry.addData("Observed max velocity (100ms average)", maxVelocity);
        telemetry.addData("Acceleration estimate (80% peak; verify repeatability)", maxAcceleration * 0.8);
        telemetry.addData("Deceleration estimate (80% peak; verify with braking tuner)", maxDeceleration * 0.8);
        if (axis == 2) {
            telemetry.addData("Heading velocity", "%.2f deg/s, %.2f rotations/s", Math.toDegrees(velocity), velocity / (2.0 * Math.PI));
            telemetry.addData("Heading velocity from pose", headingVelocityFromPose);
            telemetry.addData("Heading velocity sensor check", checkResult(headingVelocityMismatches, headingVelocityChecks));
            telemetry.addData("Heading command direction check", checkResult(headingDirectionMismatches, headingDirectionChecks));
        }
        telemetry.addData("Use units", axis == 2 ? "rad/s and rad/s^2" : "cm/s and cm/s^2");
        telemetry.update();
    }

    private String checkResult(int mismatches, int checks) {
        if (checks == 0) return "NO DATA";
        return (mismatches * 5 <= checks ? "OK " : "MISMATCH ") + mismatches + "/" + checks;
    }
}
