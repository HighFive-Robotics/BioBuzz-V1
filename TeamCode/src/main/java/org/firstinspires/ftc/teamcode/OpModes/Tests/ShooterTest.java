package org.firstinspires.ftc.teamcode.OpModes.Tests;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.targetTest;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.hoodTestAngle;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Flywheel;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Hood;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

@TeleOp
public class ShooterTest extends LinearOpMode {

    SpeediDrive drive;
    public Flywheel flywheel;
    Hood hood;
    Intake intake;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intake = new Intake(hardwareMap, false);
        drive = new SpeediDrive(hardwareMap,new Pose(),telemetry,false);
        hood = new Hood(hardwareMap,0.3,true);
        flywheel = new Flywheel(hardwareMap);

        waitForStart();
        intake.start();
        while(opModeIsActive()){

            drive.drive(gamepad1);

            if(gamepad1.rightTriggerWasPressed()){
                if(intake.getState() == Intake.States.Collect){
                    intake.setStates(Intake.States.Wait);
                } else {
                    intake.setStates(Intake.States.Collect);
                }
            }
            if(gamepad1.leftTriggerWasPressed()){
                if(intake.getState() == Intake.States.Reverse){
                    intake.setStates(Intake.States.Wait);
                } else {
                    intake.setStates(Intake.States.Reverse);
                }
            }

            if(gamepad1.rightBumperWasPressed()){
                intake.setStates(Intake.States.Transfer);
            } else if(gamepad1.rightBumperWasReleased()){
                intake.setStates(Intake.States.Wait);
            }

            if(gamepad1.crossWasPressed()){
                flywheel.setTargetRpm(targetTest);
            }
            if(gamepad1.circleWasPressed()){
                flywheel.setTargetRpm(0);
            }
            if(gamepad1.triangleWasPressed()){
                hood.setHoodDegrees(hoodTestAngle);
            }

            telemetry.addData("target:", flywheel.getTargetRpm());
            telemetry.addData("error:", flywheel.getTargetRpm() - flywheel.getRpm());
            telemetry.addData("velo:", flywheel.getRpm());
            telemetry.addData("power:", flywheel.getPower());
            flywheel.update();
            hood.update();
            intake.update();
            drive.update();
            telemetry.update();
        }
    }
}
