package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.ArmFlower;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Blocker;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Pto;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

@TeleOp
public class IntakeTest extends LinearOpMode {

    SpeediDrive drive;
    Intake intake;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new SpeediDrive(hardwareMap,new Pose(),telemetry,false);
        intake = new Intake(hardwareMap, false);

        waitForStart();
        intake.start();
        while(opModeIsActive()){

            drive.drive(gamepad1);

            if(gamepad1.rightBumperWasPressed()){
                if(intake.getState() == Intake.States.Collect){
                    intake.setStates(Intake.States.Wait);
                } else {
                    intake.setStates(Intake.States.Collect);
                }
            }
            if(gamepad1.leftBumperWasPressed()){
                if(intake.getState() == Intake.States.Reverse){
                    intake.setStates(Intake.States.Wait);
                } else {
                    intake.setStates(Intake.States.Reverse);
                }
            }

            if(gamepad1.squareWasPressed()){
                intake.blocker.setState(Blocker.States.Open);
            }

            if(gamepad1.triangleWasPressed()){
                intake.blocker.setState(Blocker.States.Closed);
            }

            if(gamepad1.dpadDownWasPressed()){
                intake.armFlower.setState(ArmFlower.States.Collect);
            }

            if(gamepad1.dpadUpWasPressed()){
                intake.armFlower.setState(ArmFlower.States.Wait);
            }

            intake.update();
            drive.update();
            intake.telemetry(telemetry);
            telemetry.addData("Amps Transfer", intake.getMotorTransfer().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Amps Intake", intake.getMotorIntake().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.update();
        }
    }
}
