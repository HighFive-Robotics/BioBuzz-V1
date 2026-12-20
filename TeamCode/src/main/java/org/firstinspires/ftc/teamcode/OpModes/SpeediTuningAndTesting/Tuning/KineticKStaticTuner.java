package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DRIVE_REFERENCE_VOLTAGE;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.Range;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

@TeleOp(name = "Kinetic Kstatic Tuner")
@Config
@Disabled
public class KineticKStaticTuner extends LinearOpMode {
    public static double scalar = 0.0001;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        SpeediDrive robot = new SpeediDrive(hardwareMap, telemetry, true);
        robot.setRunMode(SpeediDrive.RunMode.MANUAL);
        waitForStart();
        double power = 0.0;

        try {
        while (opModeIsActive()) {
            double vely = robot.getLocalizerInstance().getVelocity().getY();

            power = Range.clip(power + scalar * (vely > 20.0 ? -1 : 1), 0, 1);

            robot.motors.setMotorPowerForced(new Vector(0, power, 0));
            robot.motors.update();
            Globals.setVoltage(hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.addData("Raw duty", power);
            if (Globals.lastVoltageReadingValid)
                telemetry.addData("minPowerToOvercomeKineticFriction at 13V", power * Globals.voltage / DRIVE_REFERENCE_VOLTAGE);
            else telemetry.addLine("Invalid voltage reading: do not copy a friction value yet");
            telemetry.addData("Velocity (copy the 13V value when stable near 20 cm/s)", vely);
            telemetry.update();
            robot.update();
        }
        } finally { robot.stop(); }
    }
}
