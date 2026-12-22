package org.firstinspires.ftc.teamcode.OpModes.Tests;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.flywheelMotorNameLeft;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.flywheelMotorNameRight;

import android.annotation.SuppressLint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

@Config
@TeleOp(name = "Max acceleration")
public class FlywheelAccelerationTest extends LinearOpMode {
    public static double testPower = 1.0;        // full power gives the motor's limit
    public static double runSeconds = 0.5;       // minimum spin-up time before a plateau may end the test
    public static double lookbackSeconds = 0.25; // compare the speed now with the speed this long ago
    public static double thresholdPlateau = 10;  // RPM gained in lookbackSeconds below which the speed is flat
    public static double maxSeconds = 10;         // safety stop if the speed never flattens
    public static double windowSeconds = 0.1;    // slope window: smooths the 28-count encoder noise
    public static double margin = 0.9;           // leave ~10% of the available acceleration to the P term

    @SuppressLint("DefaultLocale")
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        DcMotorEx motor1 = hardwareMap.get(DcMotorEx.class, flywheelMotorNameLeft);
        DcMotorEx motor2 = hardwareMap.get(DcMotorEx.class, flywheelMotorNameRight);
        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("Flywheel must be completely stopped. Press START.");
        telemetry.update();
        waitForStart();
        double volts = hardwareMap.voltageSensor.iterator().next().getVoltage();

        // 1. Full power until the speed stops rising
        List<double[]> samples = new ArrayList<>();
        ElapsedTime timer = new ElapsedTime();
        motor1.setPower(testPower);
        motor2.setPower(testPower);
        String stopReason = "stopped by driver";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double now = timer.seconds();
            double rpm = motor1.getVelocity() / 28 * 60;
            samples.add(new double[]{now, rpm});

            double pastRpm = Double.NaN;
            for (int i = samples.size() - 1; i >= 0; i--) {
                if (samples.get(i)[0] <= now - lookbackSeconds) {
                    pastRpm = samples.get(i)[1];
                    break;
                }
            }
            if (now > runSeconds && !Double.isNaN(pastRpm) && Math.abs(rpm - pastRpm) < thresholdPlateau) {
                stopReason = "speed plateaued";
                break;
            }
            if (now > maxSeconds) {
                stopReason = "safety time limit (no plateau)";
                break;
            }
            if (gamepad1.bWasPressed()) {
                break;
            }
        }
        motor1.setPower(0);
        motor2.setPower(0);

        // 2. Acceleration at each sample = slope of a straight-line fit over a short window
        double peakAccel = Double.NaN, topRpm = 0;
        for (double[] p : samples) {
            topRpm = Math.max(topRpm, p[1]);
            double accel = slope(samples, p[0] - windowSeconds / 2, p[0] + windowSeconds / 2);
            if (!Double.isNaN(accel) && (Double.isNaN(peakAccel) || accel > peakAccel))
                peakAccel = accel;
        }

        // 3. Report until the OpMode is stopped
        while (opModeIsActive()) {
            telemetry.addData("Test ended", stopReason);
            telemetry.addData("Suggested maxAccel (RPM/s)", Double.isNaN(peakAccel)
                    ? "no data: check the motor and encoder"
                    : String.format("%.0f", margin * peakAccel));
            telemetry.addData("Top speed (RPM)", "%.0f", topRpm);
            telemetry.addData("Battery (V)", "%.2f", volts);
            telemetry.update();
        }
    }

    /**
     * Least-squares slope of rpm over time for the samples inside [from, to].
     * n is the number of samples
     * st is the sum of times
     * stt is the sum of times^2
     * stv is the sum of times * velocities
     */
    private static double slope(List<double[]> s, double from, double to) {
        double n = 0, st = 0, sv = 0, stt = 0, stv = 0;
        for (double[] p : s) {
            if (p[0] < from || p[0] > to) continue;
            n++;
            st += p[0];
            sv += p[1];
            stt += p[0] * p[0];
            stv += p[0] * p[1];
        }
        double den = n * stt - st * st;
        return n < 3 || den <= 0 ? Double.NaN : (n * stv - st * sv) / den;
    }
}