package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighEncoder;

@TeleOp
@Disabled
public class cmPerTickCalculus extends LinearOpMode {
    HighEncoder par, perp;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        par = new HighEncoder(hardwareMap.get(DcMotorEx.class, "EN_PAR"), true);
        perp = new HighEncoder(hardwareMap.get(DcMotorEx.class, "RBM"), true);

        par.setDirection(HighEncoder.Direction.REVERSE);
        perp.setDirection(HighEncoder.Direction.FORWARD);
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("Push the robot forward and the parallel encoder should tick up");
            telemetry.addLine("Push the robot sideways to the right and the perpendicular encoder should tick up");
            telemetry.addLine("If the ticks go down REVERSE in code, download and try again\n\n");


            telemetry.addData("ticks on parallel encoder", par.getCurrentPosition());
            telemetry.addData("ticks on perpendicular encoder", perp.getCurrentPosition());
            telemetry.update();
        }
    }
}
