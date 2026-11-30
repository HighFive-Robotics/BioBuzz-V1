package org.firstinspires.ftc.teamcode.Core.Modules.Intake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.ptoServoName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.PTOPositions.coupledPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.PTOPositions.uncoupledPose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Modules.HighModule;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;

public class Pto extends HighModule {

    private final HighServo ptoServo;
    private States state = States.None;
    double target;

    public enum States{
        Coupled,
        Uncoupled,
        None
    }

    public Pto(HardwareMap hardwareMap, double initPosition, boolean isAuto) {
        ptoServo = new HighServo(hardwareMap.get(Servo.class, ptoServoName), HighServo.RunMode.Standard, initPosition, isAuto);
        target = initPosition;
    }

    public void setState(States state){
        this.state = state;
        switch(state){
            case Coupled:
                setTarget(coupledPose);
                break;
            case Uncoupled:
                setTarget(uncoupledPose);
                break;
        }
    }

    public void setState(States state, double time){
        this.state = state;
        switch(state){
            case Coupled:
                setTarget(coupledPose, time);
                break;
            case Uncoupled:
                setTarget(uncoupledPose, time);
                break;
        }
    }

    @Override
    public void setTarget(double target) {
        this.target = target;
        ptoServo.setPosition(target);
    }

    @Override
    public void setTarget(double target, double time) {
        this.target = target;
        ptoServo.setPosition(target, time);
    }

    @Override
    public boolean atTarget() {
        return ptoServo.atTarget;
    }

    @Override
    public double getTarget() {
        return target;
    }

    public States getState() {
        return state;
    }

    public HighServo getServo() {
        return ptoServo;
    }

    public void start() {
        ptoServo.start();
    }

    @Override
    public void update() {
        ptoServo.update();
    }
}
