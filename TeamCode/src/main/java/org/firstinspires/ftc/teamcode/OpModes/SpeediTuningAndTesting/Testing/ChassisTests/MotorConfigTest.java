package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Testing.ChassisTests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;

@Disabled
@TeleOp
public class MotorConfigTest extends LinearOpMode {
    SpeediDrive drive;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new SpeediDrive(hardwareMap, telemetry,true);
        drive.setRunMode(SpeediDrive.RunMode.MANUAL);
        waitForStart();

        while (opModeIsActive()) {
            for (int i = 0; i < 4 && opModeIsActive(); i++) {
                telemetry.addLine(motorName(i) + " should be moving forward");
                telemetry.update();
                drive.motors.motors.get(i).setPowerForced(1);
                sleep(5000);
                drive.motors.motors.get(i).setPowerForced(0);
            }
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
