package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Testing.ChassisTests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Support.ControlLoopTiming;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

@Config
@TeleOp(name = "Test LQR Spline")
@Disabled
public class TestLQRSpline extends LinearOpMode {
    // BIOBUZZ: field-center coordinates in cm, +X toward blue, +Y away from the audience.
    // A long C2 loop through the aisle BETWEEN the central hive and the perimeter flowers.
    // Start at (0,-120), on the audience side of the hive, facing blue (+X, heading 90 deg).
    // Assumes the 40x40 cm footprint in Constants; keep mechanisms within that envelope.
    // Placement and clearance assumptions: README.md, Step 8.
    public static double k0X = 0, k0Y = -120;
    public static double k1X = 80, k1Y = -120;
    public static double k2X = 120, k2Y = -80;
    public static double k3X = 120, k3Y = 0;
    public static double k4X = 120, k4Y = 80;
    public static double k5X = 80, k5Y = 120;
    public static double k6X = 0, k6Y = 120;
    public static double k7X = -80, k7Y = 120;
    public static double k8X = -120, k8Y = 80;
    public static double k9X = -120, k9Y = 0;
    public static double k10X = -120, k10Y = -80;
    public static double k11X = -80, k11Y = -120;
    public static double k12X = 0, k12Y = -120;
    // Tangent handles in cm per segment parameter; matching direction at start/end.
    public static double startHandleX = 80, startHandleY = 0;
    public static double endHandleX = 80, endHandleY = 0;
    public static boolean useFixedHeading = false;
    public static double fixedHeadingDegrees = 0;
    // Reposition at the marked start before resetting odometry. A reset does not move the robot.
    public static boolean resetPoseOnRestart = true;
    public static double controlHz = 80;//60–100; applied at the start of each run
    private ControlLoopTiming loopTiming;
    private long nextTelemetryNanos;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        BezierSpline spline = buildSpline();
        Pose startPose = tangentialStartPose(spline);
        SpeediDrive drive = new SpeediDrive(hardwareMap, startPose, telemetry, true);
        telemetry.addLine("BIOBUZZ: origin at field center, +X toward blue, +Y away from audience.");
        telemetry.addData("0.1 place robot at X/Y (cm), heading (deg)", "%.1f / %.1f, %.1f",
                startPose.getX(DistanceUnit.CM), startPose.getY(DistanceUnit.CM), startPose.getHeading(AngleUnit.DEGREES));
        telemetry.addLine("One loop around the hive; assumes 40x40 cm robot with mechanisms retracted.");
        telemetry.addLine("A: restart after returning to start pose. B: stop.");
        telemetry.addData("0.2 path length (cm)", spline.getLength());
        telemetry.update();
        TelemetryPacket preview = new TelemetryPacket();
        double[][] drawing = spline.getDashboardDrawingPoints();
        preview.fieldOverlay().setStroke("#00a86b").strokePolyline(drawing[0], drawing[1]);
        FtcDashboard.getInstance().sendTelemetryPacket(preview);
        boolean wasA = false;
        boolean wasB = false;

        waitForStart();
        if (isStopRequested()) return;
        startSpline(drive, spline);

        try {
        while (opModeIsActive()) {
            if (gamepad1.a && !wasA) {
                drive.stop();
                spline = buildSpline();
                if (resetPoseOnRestart) drive.resetPosition(tangentialStartPose(spline));
                startSpline(drive, spline);
            }
            wasA = gamepad1.a;

            if (gamepad1.b && !wasB) {
                drive.setRunMode(SpeediDrive.RunMode.MANUAL);
                drive.stop();
                break;
            }
            wasB = gamepad1.b;

            double measuredDt = loopTiming.begin(System.nanoTime());
            drive.update(measuredDt);
            long now = System.nanoTime();
            if (now >= nextTelemetryNanos) {
            nextTelemetryNanos = now + 100_000_000L;
            if (drive.lqrFollower != null) drive.lqrFollower.telemetry(true);
            //keys are numbered because the dashboard sorts by key: 1 is the run itself, the follower
            //owns 2 through 7 (see LQRSplineFollower.telemetry), 6 is shared health
            telemetry.addData("1.1 result", drive.robotIsStuck ? "STOPPED: stuck"
                    : drive.lqrFollower != null && drive.lqrFollower.isFinished(drive.localizer.getPoseEstimate(), drive.localizer.getVelocity())
                    ? "AT ENDPOINT" : drive.isDone() ? "STOPPED / endpoint no longer satisfied" : "FOLLOWING");
            telemetry.addData("1.2 progress (%)", drive.getPercentageOfTrajectoryDone());
            telemetry.addData("1.3 done", drive.isDone());
            //the shared currentPosTelemetry keys are not numbered, so print the pose here instead: a
            //pose that jumps or disagrees with the real robot explains every error below it
            telemetry.addData("1.4 pose", drive.getCurrentPos());
            telemetry.addData("1.5 predicted stop pose", drive.localizer.getPredictedPoseEstimate());
            telemetry.addData("6.4 control Hz achieved", loopTiming.achievedHz());
            telemetry.addData("6.5 worst interval / work (ms)", "%.2f / %.2f",
                    1000 * loopTiming.maxIntervalSeconds(), 1000 * loopTiming.maxWorkSeconds());
            telemetry.addData("6.6 skipped ticks / overruns", "%d / %d", loopTiming.skippedTicks(), loopTiming.overruns());
            telemetry.update();
            }
            loopTiming.complete(System.nanoTime());
            long waitNanos = loopTiming.remainingNanos(System.nanoTime());
            if (waitNanos > 0) Thread.sleep(waitNanos / 1_000_000L, (int) (waitNanos % 1_000_000L));
        }
        } finally {
            drive.stop();
        }
    }

    public static BezierSpline buildSpline() {
        // A different path from the one the old control points drew: these knots are interpolated with
        // C2 joins, so there are no instantaneous curvature/yaw-rate steps to follow.
        Vector startDerivative = new Vector(startHandleX, startHandleY);
        Vector endDerivative = new Vector(endHandleX, endHandleY);
        Vector[] knots = {
                new Vector(k0X, k0Y), new Vector(k1X, k1Y), new Vector(k2X, k2Y),
                new Vector(k3X, k3Y), new Vector(k4X, k4Y), new Vector(k5X, k5Y),
                new Vector(k6X, k6Y), new Vector(k7X, k7Y), new Vector(k8X, k8Y),
                new Vector(k9X, k9Y), new Vector(k10X, k10Y), new Vector(k11X, k11Y),
                new Vector(k12X, k12Y)};
        return useFixedHeading
                ? BezierSpline.withFixedHeading(Math.toRadians(fixedHeadingDegrees), startDerivative, endDerivative, knots)
                : BezierSpline.withTangentialHeading(startDerivative, endDerivative, knots);
    }

    private void startSpline(SpeediDrive drive, BezierSpline spline) {
        loopTiming = new ControlLoopTiming(controlHz);
        nextTelemetryNanos = 0;
        drive.setSpline_withLQR(spline);
    }

    private Pose tangentialStartPose(BezierSpline spline) {
        double heading = useFixedHeading ? Math.toRadians(fixedHeadingDegrees)
                : Math.PI / 2.0 - spline.firstDerivative(0).getRelativeHeading();
        Vector start = spline.calculate(0);
        return new Pose(start.getX(), start.getY(), DistanceUnit.CM, heading, AngleUnit.RADIANS);
    }
}
