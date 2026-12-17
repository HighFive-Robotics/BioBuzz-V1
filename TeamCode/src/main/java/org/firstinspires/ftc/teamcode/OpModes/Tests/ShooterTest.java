package org.firstinspires.ftc.teamcode.OpModes.Tests;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.targetTest;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveAudience;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveFlower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.degreeTest;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.positionTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Flywheel;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Turret;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

@TeleOp
public class ShooterTest extends LinearOpMode {

    SpeediDrive drive;
    public Flywheel flywheel;
    Intake intake;
    public Turret turret;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intake = new Intake(hardwareMap, false);
        drive = new SpeediDrive(hardwareMap,new Pose(),telemetry,false);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap, intake.getMotorTransfer().motor, Constants.Color.Blue,0.5,true);

        waitForStart();
        intake.start();
        turret.start();
        while(opModeIsActive()){

            drive.driveFieldCentric(gamepad1, drive.localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));

            if(gamepad1.psWasPressed()){
                drive.localizer.resetPosition(new Pose(-19.2,17.7, DistanceUnit.CM, 0,AngleUnit.DEGREES));
            }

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

            if(gamepad1.rightTriggerWasPressed()){
                intake.setStates(Intake.States.Transfer);
            } else if(gamepad1.rightTriggerWasReleased()){
                intake.setStates(Intake.States.Collect);
            }

            if(gamepad1.crossWasPressed()){
                flywheel.setTargetRpm(targetTest);
            }
            if(gamepad1.circleWasPressed()){
                flywheel.setTargetRpm(0);
            }
            if(gamepad1.triangleWasPressed()){
                turret.setTargetDegrees(degreeTest);
            }
            if(gamepad1.squareWasPressed()){
                turret.reset();
            }

            if(gamepad1.dpad_right){
                turret.getTargetAngleFromPose(drive.localizer.getPoseEstimate(), RedHiveAudience);
            }

            if(gamepad1.dpad_left){
                turret.getTargetAngleFromPose(drive.localizer.getPoseEstimate(), RedHiveFlower);
            }

            telemetry.addData("target:", flywheel.getTargetRpm());
            telemetry.addData("error:", flywheel.getTargetRpm() - flywheel.getRpm());
            telemetry.addData("velo:", flywheel.getRpm());
            telemetry.addData("power:", flywheel.getPower());
            telemetry.addData("turret pose servo:", turret.turret.getTarget());
            telemetry.addData("turret pose ticks:", turret.getTicks());
            telemetry.addData("turret angle degrees:", turret.getCurrentAngleDegrees());
            telemetry.addData("Pose", drive.localizer.getPoseEstimate());

            /*intake.telemetry(telemetry);
            telemetry.addData("Amps Transfer", intake.getMotorTransfer().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Amps Intake", intake.getMotorIntake().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Amps Shooter", flywheel.getMotor().motor.getCurrent(CurrentUnit.AMPS));*/
            flywheel.update();
            intake.update();
            turret.update();
            drive.update();
            telemetry.update();
        }
    }
}
