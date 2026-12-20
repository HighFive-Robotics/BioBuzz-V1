package org.firstinspires.ftc.teamcode.OpModes.Autos;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.forwardMultiplier;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.lateralMultiplier;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.ArmFlower;
import org.firstinspires.ftc.teamcode.Core.Modules.Robot;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

@Autonomous
public class AutoSolo extends LinearOpMode {
    ElapsedTime timer = new ElapsedTime();
    public Robot robot;

    int state = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, new Pose(-17.7, 135, DistanceUnit.CM, 180, AngleUnit.DEGREES), true, telemetry);
        try {
            sleep(500);
        } catch (RuntimeException e) {
            throw new RuntimeException(e);
        }
        robot.shooter.turret.reset();
        waitForStart();
        robot.start();
        timer.reset();

        while (opModeIsActive()) {
            switch (state) {
                case 0:
                    if (timer.milliseconds() >= 0) {
                        robot.drive.setTargetPose(new Pose(-17.7, 125, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        state = 1;
                    }
                    break;
                case 1:
                    if(robot.drive.isDone() && robot.shooter.atTarget()){
                        robot.setAction(Robot.Actions.ShootAuto);
                        state++;
                    }
                    break;
                case 2:
                    if(robot.lastAction == Robot.Actions.StopShoot){
                        robot.drive.setMaxPower(0.4);
                        robot.drive.setTargetPose(new Pose(-17.7, 20, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        robot.drive.setMaxPower(0.4);
                        timer.reset();
                        state++;
                    }
                    break;
                case 3:
                    if(robot.drive.isDone() || timer.milliseconds() >= 4500){
                        timer.reset();
                        state++;
                    }
                    break;
                case 4:
                    if(robot.drive.isDone() && timer.milliseconds() >= 1500){
                        robot.drive.setTargetPose(new Pose(-280, 75, DistanceUnit.CM, -90, AngleUnit.DEGREES), true);
                        lateralMultiplier = 4;
                        state++;
                    }
                    break;
                case 5:
                    if(robot.drive.reachedTarget(10)){
                        robot.drive.setTargetPose(new Pose(-280, 120, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 6:
                    if(robot.drive.isDone()){
                        robot.setAction(Robot.Actions.ShootAuto);
                        state++;
                    }
                    break;
                case 7:
                    if(robot.lastAction == Robot.Actions.StopShoot){
                        robot.drive.setTargetPose(new Pose(-280, 120, DistanceUnit.CM, -90, AngleUnit.DEGREES), true);
                        robot.intake.armFlower.setState(ArmFlower.States.Collect);
                        state++;
                    }
                    break;
                case 8:
                    if(robot.drive.isDone()){
                        robot.drive.setTargetPose(new Pose(-300, 80, DistanceUnit.CM, -90, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 9:
                    if(robot.drive.isDone() || timer.milliseconds() >= 3000) {
                        timer.reset();
                        state++;
                    }
                    break;
                case 10:
                    if(robot.drive.isDone() && timer.milliseconds() >= 1500){
                        robot.drive.setTargetPose(new Pose(-280, 80, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 11:
                    if(robot.drive.isDone()){
                        robot.setAction(Robot.Actions.ShootAuto);
                        state = 12;
                    }
                    break;
                case 12:
                    if(robot.lastAction == Robot.Actions.StopShoot){
                        robot.drive.setTargetPose(new Pose(-280, 70, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        robot.intake.armFlower.setState(ArmFlower.States.Wait);
                        state++;
                    }
                    break;
                case 13:
                    if(robot.drive.isDone()){
                        robot.drive.setTargetPose(new Pose(-140, 70, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        robot.intake.armFlower.setState(ArmFlower.States.Collect);
                        lateralMultiplier = 4;
                        state++;
                    }
                    break;
                case 14:
                    if(robot.drive.isDone()){
                        robot.drive.setTargetPose(new Pose(-280, 100, DistanceUnit.CM, 180, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 15:
                    if(robot.drive.reachedTarget(5)){
                        robot.drive.setTargetPose(new Pose(-280, 130, DistanceUnit.CM, 0, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 16:
                    if(robot.drive.isDone()){
                        robot.setAction(Robot.Actions.ShootAuto);
                        robot.intake.armFlower.setState(ArmFlower.States.Wait);
                        state = 20;
                    }
                    break;
                case 20:
                    if(robot.lastAction == Robot.Actions.StopShoot){
                        robot.drive.setTargetPose(new Pose(-270, 40, DistanceUnit.CM, 0, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 30:
                    if(robot.lastAction == Robot.Actions.StopShoot){
                        robot.drive.setTargetPose(new Pose(-240, 70, DistanceUnit.CM, 0, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
                case 31:
                    if(robot.drive.reachedTarget(5)){
                        robot.drive.setTargetPose(new Pose(-240, 40, DistanceUnit.CM, 0, AngleUnit.DEGREES), true);
                        state++;
                    }
                    break;
            }
            robot.shooter.updateShooter(robot.drive.localizer.getPoseEstimate(), true, telemetry);
            robot.update();
        }
    }
}