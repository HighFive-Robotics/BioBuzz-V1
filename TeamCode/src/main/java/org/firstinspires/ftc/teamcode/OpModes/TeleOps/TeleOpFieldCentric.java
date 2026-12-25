package org.firstinspires.ftc.teamcode.OpModes.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.ArmFlower;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Robot;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

@TeleOp
public class TeleOpFieldCentric extends LinearOpMode {
    public Robot robot;
    boolean shouldAutoAlign = true;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, new Pose(),false, telemetry);
        waitForStart();
        robot.start();
        while (opModeIsActive()) {
            if(gamepad1.psWasPressed()){
                robot.drive.localizer.resetPosition(new Pose(-19.2,17.7, DistanceUnit.CM, 0,AngleUnit.DEGREES));
            }

            if(gamepad1.dpadUpWasPressed()){
                robot.drive.localizer.resetPosition(new Pose(-150,90, DistanceUnit.CM, 90,AngleUnit.DEGREES));
            }

            if(gamepad1.triangleWasPressed()){
                shouldAutoAlign = !shouldAutoAlign;
                robot.shooter.turret.setTarget(0);
            }

            robot.drive.driveFieldCentric(gamepad1, robot.drive.localizer.getPoseEstimate().getHeading(AngleUnit.RADIANS));

            if(gamepad1.rightBumperWasPressed()){
                if(robot.intake.getState() == Intake.States.Collect){
                    robot.intake.setStates(Intake.States.Wait);
                } else {
                    robot.intake.setStates(Intake.States.Collect);
                }
            }
            if(gamepad1.leftBumperWasPressed()){
                if(robot.intake.getState() == Intake.States.Reverse){
                    robot.intake.setStates(Intake.States.Wait);
                } else {
                    robot.intake.setStates(Intake.States.Reverse);
                }
            }

            if(gamepad1.rightTriggerWasPressed()){
                robot.setAction(Robot.Actions.Shoot);
            } else if(gamepad1.rightTriggerWasReleased()){
                robot.setAction(Robot.Actions.StopShoot);
            }

            if(gamepad1.rightStickButtonWasPressed()){
                if(robot.intake.armFlower.getState() == ArmFlower.States.Collect){
                    robot.intake.armFlower.setState(ArmFlower.States.Wait);
                } else {
                    robot.intake.armFlower.setState(ArmFlower.States.Collect);
                }
            }

            if(gamepad2.rightBumperWasPressed()){
                robot.shooter.turret.setOffset(0);
            }
            if(gamepad2.dpadLeftWasPressed()){
                robot.shooter.turret.addOffsetDegrees(-4);
            }
            if(gamepad2.dpadRightWasPressed()){
                robot.shooter.turret.addOffsetDegrees(4);
            }

            telemetry.addData("target:", robot.shooter.flywheel.getTargetRpm());
            telemetry.addData("velocity:", robot.shooter.flywheel.getRpm());
            telemetry.addData("at target:", robot.shooter.flywheel.atTarget());
            robot.shooter.updateShooter(robot.drive.localizer.getPoseEstimate(), shouldAutoAlign, telemetry);
            telemetry.addData("Pose", robot.drive.localizer.getPoseEstimate());
            robot.update();
            telemetry.update();
        }
    }
}