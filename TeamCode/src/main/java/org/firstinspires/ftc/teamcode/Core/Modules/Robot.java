package org.firstinspires.ftc.teamcode.Core.Modules;

import static org.firstinspires.ftc.teamcode.Core.Modules.Robot.Actions.StopShootAuto;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals.setVoltage;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Modules.Outtake.Shooter;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

import java.util.List;

public class Robot implements Module{

    HardwareMap hardwareMap;
    ElapsedTime timerShoot = new ElapsedTime();
    ElapsedTime timerVoltage = new ElapsedTime();
    public List<LynxModule> allHubs;
    public Actions lastAction = Actions.None;
    public SpeediDrive drive;
    public Intake intake;
    public Shooter shooter;
    public Led led;
    boolean shoot = false, stopShoot = false, shootAuto = false, stopShootAuto = false;

    public enum Actions {
        Shoot,
        StopShoot,
        ShootAuto,
        StopShootAuto,
        None,
    }

    public Robot(HardwareMap hw, Pose startPose, boolean isAuto, Telemetry telemetry){
        hardwareMap = hw;
        intake = new Intake(hw, isAuto);
        shooter = new Shooter(hw, intake.getMotorTransfer().motor, isAuto);
        led = new Led(hw);
        if(isAuto){
            drive = new SpeediDrive(hw, startPose, telemetry, false, true);
            drive.localizer.odo.recalibrateIMU();

        } else {
            drive = new SpeediDrive(hw, startPose, telemetry, true, false);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    public void setAction(Actions action) {
        lastAction = action;
        switch (action) {
            case Shoot:
                shoot = true;
                timerShoot.reset();
                break;
            case StopShoot:
                stopShoot = true;
                break;
            case ShootAuto:
                shootAuto = true;
                break;
            case StopShootAuto:
                intake.setStates(Intake.States.Collect);
                stopShootAuto = false;
                break;
        }
    }

    public void start(){
        intake.start();
        shooter.start();
        intake.setStates(Intake.States.Collect);
    }

    @Override
    public void update() {
        if(timerVoltage.milliseconds() >= 1000){
            setVoltage(hardwareMap.voltageSensor.iterator().next().getVoltage());
            timerVoltage.reset();
        }

        if(lastAction == Actions.Shoot && shoot){
            shoot = false;
            intake.setStates(Intake.States.Transfer);
        }
        if(lastAction == Actions.StopShoot && stopShoot){
            stopShoot = false;
            intake.setStates(Intake.States.Collect);
        }
        if(lastAction == Actions.ShootAuto && shootAuto){
            shootAuto = false;
            intake.setStates(Intake.States.Transfer);
            timerShoot.reset();
            stopShootAuto = true;
        }
        if(stopShootAuto && timerShoot.milliseconds() >= 1500){
            setAction(StopShootAuto);
        }

        intake.update();
        shooter.update();
        led.update();
        drive.update();

        if(intake.isFull()){
            led.setColor(Constants.Color.Green);
        } else {
            led.setColor(Constants.Color.None);
        }

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
