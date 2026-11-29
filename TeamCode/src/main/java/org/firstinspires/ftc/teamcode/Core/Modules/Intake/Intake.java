package org.firstinspires.ftc.teamcode.Core.Modules.Intake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.breakBeamNameDown;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.breakBeamNameUp;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.ArmIntake.waitPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.BlockerPositions.closedPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.antiControlPower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.collectPower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.reversePower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.waitPower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.PTOPositions.uncoupledPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.safetyPercentage;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.sensorTime;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

public class Intake implements Module {

    ElapsedTime timer = new ElapsedTime();
    public Pto pto;
    public Blocker blocker;
    public ArmFlower armFlower;
    public HighMotor intakeMotor;
    public DigitalChannel breakBeamDown, breakBeamUp;
    public Powers Power = Powers.Wait;
    double power = 0;
    private int readsUp = 0, readsDown = 0, positivesUp = 0, positivesDown = 0;
    double positivePercentageUp = 0, positivePercentageDown = 0;
    public boolean PollenUp = false, PollenDown = false, isFull = false;

    public enum Powers{
        Collect,
        AntiControl,
        Wait,
        Reverse,
    }

    public Intake(HardwareMap hwMap, boolean isAuto){
        intakeMotor = new HighMotor(hwMap.get(DcMotorEx.class, Constants.DeviceNames.intakeMotorName), 1);

        pto = new Pto(hwMap, uncoupledPose, isAuto);
        blocker = new Blocker(hwMap, closedPose,isAuto);
        armFlower = new ArmFlower(hwMap, waitPose,isAuto);

        breakBeamUp = hwMap.get(DigitalChannel.class, breakBeamNameUp);
        breakBeamUp.setMode(DigitalChannel.Mode.INPUT);
        breakBeamDown = hwMap.get(DigitalChannel.class, breakBeamNameDown);
        breakBeamDown.setMode(DigitalChannel.Mode.INPUT);
    }

    public void start(){
        pto.start();
        blocker.start();
        armFlower.start();
    }

    public void setPower(Powers power) {
        this.Power = power;
        switch(Power){
                case Collect:
                    setPower(collectPower);
                    break;
                case AntiControl:
                    setPower(antiControlPower);
                    break;
                case Wait:
                    setPower(waitPower);
                    break;
                case Reverse:
                    setPower(reversePower);
                    break;
        }
    }

    public void setPower(Powers power, double time) {
        this.Power = power;
        switch(Power){
            case Collect:
                setPower(collectPower, time);
                break;
            case AntiControl:
                setPower(antiControlPower, time);
                break;
            case Wait:
                setPower(waitPower, time);
                break;
            case Reverse:
                setPower(reversePower, time);
                break;
        }
    }

    public void setPower(double power) {
        this.power = power;
        intakeMotor.setPower(power);
    }

    public void setPower(double power, double time) {
        this.power = power;
        intakeMotor.setPower(power, time);
    }

    public double getPower(){
        return power;
    }

    public void updateSensors(){
        if(sensorTime >= timer.milliseconds()){
            readsUp++;
            if(breakBeamUp.getState()){
                positivesUp++;
            }
            readsDown++;
            if(breakBeamDown.getState()){
                positivesDown++;
            }
        } else {
            timer.reset();

            positivePercentageUp = (double) positivesUp / readsUp * 100;
            readsUp = 0;
            positivesUp = 0;
            PollenUp = positivePercentageUp >= safetyPercentage;

            positivePercentageDown = (double) positivesDown / readsDown * 100;
            readsDown = 0;
            positivesDown = 0;
            PollenDown = positivePercentageDown >= safetyPercentage;
            isFull = PollenUp && PollenDown;
        }
    }

    @Override
    public void update() {
        updateSensors();
        intakeMotor.update();
        pto.update();
        blocker.update();
        armFlower.update();
    }
}
