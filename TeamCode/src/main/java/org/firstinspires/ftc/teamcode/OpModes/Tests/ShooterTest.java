package org.firstinspires.ftc.teamcode.OpModes.Tests;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.targetTest;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.degreeTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Led;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Shooter;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

@TeleOp
public class ShooterTest extends LinearOpMode {

    SpeediDrive drive;
    Shooter shooter;
    Intake intake;
    Led led;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intake = new Intake(hardwareMap, false);
        drive = new SpeediDrive(hardwareMap,new Pose(),telemetry,false);
        shooter = new Shooter(hardwareMap,intake.getMotorTransfer().motor,false);
        led = new Led(hardwareMap);

        waitForStart();
        intake.start();
        shooter.start();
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
                shooter.flywheel.setTargetRpm(targetTest);
            }
            if(gamepad1.circleWasPressed()){
                shooter.flywheel.setTargetRpm(0);
            }
            if(gamepad1.triangleWasPressed()){
                shooter.turret.setTargetDegrees(degreeTest);
            }
            if(gamepad1.squareWasPressed()){
                shooter.turret.reset();
            }

            if(gamepad1.dpadLeftWasPressed()){
                shooter.turret.addOffsetDegrees(-2);
            }
            if(gamepad1.dpadRightWasPressed()){
                shooter.turret.addOffsetDegrees(2);
            }

            telemetry.addData("target:", shooter.flywheel.getTargetRpm());
            telemetry.addData("velocity:", shooter.flywheel.getRpm());
            telemetry.addData("at target:", shooter.flywheel.atTarget());

            /*telemetry.addData("power:", shooter.flywheel.getPower());
            telemetry.addData("turret pose servo:", shooter.turret.turret.getTarget());
            telemetry.addData("turret pose ticks:", shooter.turret.getTicks());
            telemetry.addData("turret angle degrees:",shooter.turret.getCurrentAngleDegrees());


            intake.telemetry(telemetry);
            +++++
            telemetry.addData("Amps Transfer", intake.getMotorTransfer().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Amps Intake", intake.getMotorIntake().motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Amps Shooter", flywheel.getMotor().motor.getCurrent(CurrentUnit.AMPS));*/

            if(shooter.turret.atTarget()){
                led.setColor(Constants.Color.Green);
            } else {
                led.setColor(Constants.Color.Purple);
            }
            //shooter.updateShooter(drive.localizer.getPoseEstimate(), false, telemetry);
            shooter.turret.setTarget(0);
            telemetry.addData("Pose", drive.localizer.getPoseEstimate());
            shooter.update();
            intake.update();
            drive.update();
            led.update();
            telemetry.update();
        }
    }
}
