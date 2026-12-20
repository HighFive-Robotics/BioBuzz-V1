package org.firstinspires.ftc.teamcode.OpModes.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Robot;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;


@Autonomous
public class AutoParkRight extends LinearOpMode {
    ElapsedTime timer = new ElapsedTime();
    public Robot robot;

    int state = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, new Pose(-203, 19, DistanceUnit.CM, 0, AngleUnit.DEGREES), true, telemetry);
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
                        robot.drive.setTargetPose(new Pose(-240, 40, DistanceUnit.CM, 0, AngleUnit.DEGREES), true);
                        state = 1;
                    }
                    break;
                case 1:

                    break;
            }
            robot.shooter.updateShooter(robot.drive.localizer.getPoseEstimate(), true, telemetry);
            robot.update();
        }
    }
}