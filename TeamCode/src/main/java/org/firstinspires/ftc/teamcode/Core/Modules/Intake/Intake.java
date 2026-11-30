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

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

public class Intake implements Module {

    public Pto pto;
    public Blocker blocker;
    public ArmFlower armFlower;
    private final ElapsedTime timer = new ElapsedTime();
    private final HighMotor intakeMotor;
    private final DigitalChannel breakBeamDown, breakBeamUp;
    private Powers Power = Powers.Wait;
    private States state = States.Wait;
    private double power = 0;
    private int reads = 0, positivesUp = 0, positivesDown = 0;
    private double positivePercentageUp = 0, positivePercentageDown = 0;
    private boolean PollenUp = false, PollenDown = false, isFull = false;
    private boolean transferReady = false, shouldStartTransfer = false;

    public enum Powers{
        Collect,
        AntiControl,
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

        pto = new Pto(hwMap, uncoupledPose, isAuto);
        blocker = new Blocker(hwMap, closedPose, isAuto);
        armFlower = new ArmFlower(hwMap, waitPose, isAuto);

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

    public void setStates(States state) {
        this.state = state;
        switch(state){
            case Collect:
                pto.setState(Pto.States.Uncoupled);
                blocker.setState(Blocker.States.Closed);
                setPower(collectPower);
                break;
            case Transfer:
                setPower(collectPower);
                blocker.setState(Blocker.States.Open, 0);
                shouldStartTransfer = true;
                break;
            case Wait:
                pto.setState(Pto.States.Uncoupled);
                blocker.setState(Blocker.States.Closed);
                setPower(waitPower);
                break;
            case Reverse:
                pto.setState(Pto.States.Uncoupled);
                blocker.setState(Blocker.States.Closed);
                setPower(reversePower);
                break;
        }
    }

    public States getState(){
        return state;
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

    public HighMotor getMotor(){
        return intakeMotor;
    }

    public DigitalChannel getBreakBeamUp(){
        return breakBeamUp;
    }

    public DigitalChannel getBreakBeamDown(){
        return breakBeamDown;
    }

    @Override
    public void update() {

        if(state == States.Collect){
            if(isFull){
                setPower(antiControlPower);
            } else {
                setPower(Powers.Collect);
            }
        }

        transferReady = false;
        if(state == States.Transfer){
            if(blocker.atTarget() && shouldStartTransfer){
                pto.setState(Pto.States.Coupled);
                shouldStartTransfer = false;
                transferReady = true;
            }
        }

        updateSensors();
        intakeMotor.update();
        pto.update();
        blocker.update();
        armFlower.update();
    }
}
