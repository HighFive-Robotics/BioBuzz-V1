package org.firstinspires.ftc.teamcode.Core.Modules.Intake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.breakBeamNameDown;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.breakBeamNameUp;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.ArmIntake.waitPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.BlockerPositions.closedPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.antiControlPowerIntake;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.collectPowerIntake;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.reversePowerIntake;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakePowers.waitPowerIntake;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakeSensorsContstants.maxCurrentDrawnIntake;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakeSensorsContstants.safetyPercentage;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.IntakeSensorsContstants.sensorTime;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.TransferPowers.collectPowerTransfer;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.TransferPowers.powerTransferBaseTransfer;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.TransferPowers.reversePowerTransfer;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.TransferPowers.waitPowerTransfer;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

public class Intake implements Module {

    public Blocker blocker;
    public ArmFlower armFlower;
    private final ElapsedTime timer = new ElapsedTime();
    private final HighMotor intakeMotor, transferMotor;
    private final DigitalChannel breakBeamDown, breakBeamUp;
    private IntakePowers PowerIntake = IntakePowers.Wait;
    private TransferPowers PowerTransfer = TransferPowers.Wait;
    private States state = States.Wait;
    private double powerIntake = 0, powerTransfer = 0;
    private int reads = 0, positivesUp = 0, positivesDown = 0;
    private double positivePercentageUp = 0, positivePercentageDown = 0;
    private boolean PollenUp = false, PollenDown = false, isFull = false;
    private boolean transferReady = false, shouldStartTransfer = false;

    public enum IntakePowers {
        Collect,
        AntiControl,
        Wait,
        Reverse,
    }

    public enum TransferPowers {
        Collect,
        Transfer,
        Wait,
        Reverse,
    }

    public enum States{
        Collect,
        Transfer,
        Wait,
        Reverse,
    }

    public Intake(HardwareMap hwMap, boolean isAuto){
        intakeMotor = new HighMotor(hwMap.get(DcMotorEx.class, Constants.DeviceNames.intakeMotorName), 1);
        transferMotor = new HighMotor(hwMap.get(DcMotorEx.class, Constants.DeviceNames.transferMotorName), 1);

        blocker = new Blocker(hwMap, closedPose, isAuto);
        armFlower = new ArmFlower(hwMap, waitPose, isAuto);

        breakBeamUp = hwMap.get(DigitalChannel.class, breakBeamNameUp);
        breakBeamUp.setMode(DigitalChannel.Mode.INPUT);
        breakBeamDown = hwMap.get(DigitalChannel.class, breakBeamNameDown);
        breakBeamDown.setMode(DigitalChannel.Mode.INPUT);
    }

    public void start(){
        blocker.start();
        armFlower.start();
    }

    public void setStates(States state) {
        this.state = state;
        switch(state){
            case Collect:
                blocker.setState(Blocker.States.Closed);
                setPowerIntake(IntakePowers.Collect);
                setPowerTransfer(TransferPowers.Collect);
                transferReady = false;
                break;
            case Transfer:
                blocker.setState(Blocker.States.Open, 0);
                shouldStartTransfer = true;
                break;
            case Wait:
                blocker.setState(Blocker.States.Closed);
                setPowerIntake(IntakePowers.Wait);
                setPowerTransfer(TransferPowers.Wait);
                transferReady = false;
                break;
            case Reverse:
                blocker.setState(Blocker.States.Closed);
                setPowerIntake(IntakePowers.Reverse);
                setPowerTransfer(TransferPowers.Reverse);
                transferReady = false;
                break;
        }
    }

    public States getState(){
        return state;
    }

    public void setPowerIntake(IntakePowers PowerIntake) {
        this.PowerIntake = PowerIntake;
        switch(PowerIntake) {
            case Collect:
                setPowerIntake(collectPowerIntake);
                break;
            case AntiControl:
                setPowerIntake(antiControlPowerIntake);
                break;
            case Wait:
                setPowerIntake(waitPowerIntake);
                break;
            case Reverse:
                setPowerIntake(reversePowerIntake);
                break;
        }
    }

    public void setPowerTransfer(TransferPowers PowerTransfer) {
        this.PowerTransfer = PowerTransfer;
        switch(PowerTransfer) {
            case Collect:
                setPowerTransfer(collectPowerTransfer);
                break;
            case Transfer:
                setPowerTransfer(Constants.IntakeConstants.TransferPowers.powerTransfer);
                break;
            case Wait:
                setPowerTransfer(waitPowerTransfer);
                break;
            case Reverse:
                setPowerTransfer(reversePowerTransfer);
                break;
        }
    }

    public void setPowerIntake(double powerIntake) {
        this.powerIntake = powerIntake;
        intakeMotor.setPower(powerIntake);
    }

    public void setPowerTransfer(double powerTransfer) {
        this.powerTransfer = powerTransfer;
        transferMotor.setPower(powerTransfer);
    }

    public double getPowerIntake(){
        return powerIntake;
    }

    public double getPowerTransfer(){
        return powerTransfer;
    }

    public void updateSensors(){
        if(sensorTime >= timer.milliseconds()){
            reads++;
            if(breakBeamUp.getState()){
                positivesUp++;
            }
            if(breakBeamDown.getState()){
                positivesDown++;
            }
        } else {
            timer.reset();
            positivePercentageUp = (double) positivesUp / reads * 100;
            positivesUp = 0;
            PollenUp = positivePercentageUp >= safetyPercentage;

            positivePercentageDown = (double) positivesDown / reads * 100;
            reads = 0;
            positivesDown = 0;
            PollenDown = positivePercentageDown >= safetyPercentage;
            isFull = PollenUp && PollenDown;
        }
    }

    public void telemetry(Telemetry telemetry){
        telemetry.addData("BreakBeam Up: ", breakBeamUp.getState());
        telemetry.addData("BreakBeam Down: ", breakBeamDown.getState());
        telemetry.addData("Percentage Up: ", positivePercentageUp);
        telemetry.addData("Percentage Down: ", positivePercentageDown);
        telemetry.addData("Positive Up: ", PollenUp);
        telemetry.addData("Positive Down: ", PollenDown);
        telemetry.addData("Is Full: ", isFull);
    }

    public boolean isFull(){
        return isFull;
    }

    public boolean isTransferReady(){
        return transferReady;
    }

    public HighMotor getMotorIntake(){
        return intakeMotor;
    }

    public HighMotor getMotorTransfer(){
        return transferMotor;
    }

    public DigitalChannel getBreakBeamUp(){
        return breakBeamUp;
    }

    public DigitalChannel getBreakBeamDown(){
        return breakBeamDown;
    }

    @Override
    public void update() {

        if(state == States.Collect) {
            if (isFull) {
                setPowerIntake(IntakePowers.AntiControl);
            } else {
                setPowerIntake(IntakePowers.Collect);
            }
            if(PollenUp && transferMotor.motor.getCurrent(CurrentUnit.AMPS) >= maxCurrentDrawnIntake){
                setPowerTransfer(TransferPowers.Wait);
            }
        }

        if(shouldStartTransfer && blocker.atTarget()){
            setPowerIntake(IntakePowers.Collect);
            setPowerTransfer(TransferPowers.Transfer);
            shouldStartTransfer = false;
        }

        /*
            if(state == States.Transfer){
            Constants.IntakeConstants.TransferPowers.powerTransfer = powerTransferBaseTransfer * Globals.voltage / 14.0;
            setPowerTransfer(powerTransfer);
        }
         */

        updateSensors();
        intakeMotor.update();
        transferMotor.update();
        blocker.update();
        armFlower.update();
    }
}