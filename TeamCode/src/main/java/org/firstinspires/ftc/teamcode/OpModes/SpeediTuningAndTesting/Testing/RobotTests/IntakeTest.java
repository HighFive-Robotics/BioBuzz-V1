package org.firstinspires.ftc.teamcode.OpModes.SpeediTuningAndTesting.Testing.RobotTests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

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
                if(intake.Power == Intake.Powers.Collect){
                    intake.setPower(Intake.Powers.Wait);
                } else {
                    intake.setPower(Intake.Powers.Collect);
                }
            }
            if(gamepad1.leftBumperWasPressed()){
                if(intake.Power == Intake.Powers.Reverse){
                    intake.setPower(Intake.Powers.Wait);
                } else {
                    intake.setPower(Intake.Powers.Reverse);
                }
            }

            if(gamepad1.crossWasPressed()){
                intake.pto.setState(Pto.States.Coupled);
            }

            if(gamepad1.circleWasPressed()){
                intake.pto.setState(Pto.States.Uncoupled);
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
            telemetry.addData("BreakBeam Up: ", intake.breakBeamUp);
            telemetry.addData("BreakBeam Down: ", intake.breakBeamUp);
            telemetry.addData("Positive Up: ", intake.PollenUp);
            telemetry.addData("Positive Down: ", intake.PollenDown);
            telemetry.addData("Is Full: ", intake.isFull);
            telemetry.update();
        }
    }
}
