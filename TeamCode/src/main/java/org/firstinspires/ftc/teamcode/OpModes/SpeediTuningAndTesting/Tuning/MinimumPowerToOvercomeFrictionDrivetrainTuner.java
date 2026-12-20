package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DRIVE_REFERENCE_VOLTAGE;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

@Config
@TeleOp
@Disabled
public class MinimumPowerToOvercomeFrictionDrivetrainTuner extends LinearOpMode {
    public static int iterations = 5;

    double[] sums = new double[4];
    double[] sumsV = new double[4];

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        SpeediDrive drive = new SpeediDrive(hardwareMap, new Pose(), telemetry,true);
        drive.setRunMode(SpeediDrive.RunMode.MANUAL);
        //reset sums in case the opmode is restarted (statics keep their values between runs)
        sums = new double[4];
        sumsV = new double[4];
        double[] minPowersToOvercomeFriction = new double[4];

        Pose robotPose;
        drive.motors.resetMinPowersToOvercomeFriction();

        waitForStart();

        for (int i = 0; i < 4 && opModeIsActive(); i++) {

            for (int a = 0; a < iterations && opModeIsActive(); a++) {
                drive.resetPosition(new Pose());
                long start = System.currentTimeMillis();
                for (double j = 0; j < 1 && opModeIsActive(); j = (double) (System.currentTimeMillis() - start) / (15000.0)) {
                    drive.update();
                    drive.motors.motors.get(i).setPowerCompensated(j);

                    robotPose = drive.getLocalizerInstance().getPoseEstimate();
                    if (Math.abs(robotPose.getX(DistanceUnit.CM)) > 1 || Math.abs(robotPose.getY(DistanceUnit.CM)) > 1 || Math.abs(robotPose.getHeading(AngleUnit.RADIANS)) > Math.toRadians(1.3)) {
                        minPowersToOvercomeFriction[i] = j;
                        break;
                    }
                    telemetry.addData(motorName(i) + " current power: ", j);
                    telemetry.update();
                }

                drive.motors.motors.get(i).setPowerCompensated(0.0);

                sums[i] += minPowersToOvercomeFriction[i] * (Globals.voltage / DRIVE_REFERENCE_VOLTAGE);
                sumsV[i] += minPowersToOvercomeFriction[i];

                long waitStart = System.currentTimeMillis();
                while (opModeIsActive() && System.currentTimeMillis() - waitStart < 1000) {
                    drive.update();
                }
            }

            telemetry.addData(motorName(i)+ " AVERAGE min power at 13V", sums[i] / iterations + "");
            telemetry.update();
        }

        while (opModeIsActive()) {
            for (int i = 0; i < 4 && opModeIsActive(); i++) {
                telemetry.addData(motorName(i) + " raw duty: ", sumsV[i] / iterations);
                telemetry.addData(motorName(i) + " min power at 13V: ", sums[i] / iterations);
            }
            telemetry.update();
        }
    }

    public String motorName(int number) {
        switch (number) {
            case 0:
                return "LFM";
            case 1:
                return "LBM";
            case 2:
                return "RFM";
            case 3:
                return "RBM";
        }
        return "";
    }
}