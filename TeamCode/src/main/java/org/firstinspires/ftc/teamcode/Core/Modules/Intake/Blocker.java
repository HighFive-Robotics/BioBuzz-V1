package org.firstinspires.ftc.teamcode.Core.Modules.Intake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.blockerServoName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.BlockerPositions.closedPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.BlockerPositions.openPose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Modules.HighModule;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;

public class Blocker extends HighModule {

    private final HighServo blocker;
    private States state = States.None;
    private double target;

    public enum States{
        Open,
        Closed,
        None
    }

    public Blocker(HardwareMap hardwareMap, double initPosition, boolean isAuto) {
        blocker = new HighServo(hardwareMap.get(Servo.class, blockerServoName), HighServo.RunMode.Standard, initPosition, isAuto);
        target = initPosition;
    }

    public void setState(States state){
        this.state = state;
        switch(state){
            case Open:
                setTarget(openPose);
                break;
            case Closed:
                setTarget(closedPose);
                break;
        }
    }

    public void setState(States state, double time){
        this.state = state;
        switch(state){
            case Open:
                setTarget(openPose, time);
                break;
            case Closed:
                setTarget(closedPose, time);
                break;
        }
    }

    @Override
    public void setTarget(double target) {
        this.target = target;
        blocker.setPosition(target);
    }

    @Override
    public void setTarget(double target, double time) {
        this.target = target;
        blocker.setPosition(target, time);
    }

    @Override
    public boolean atTarget() {
        return blocker.atTarget();
    }

    @Override
    public double getTarget() {
        return target;
    }

    public States getState() {
        return state;
    }

    public void start() {
        blocker.start();
    }

    public HighServo getServo() {
        return blocker;
    }

    @Override
    public void update() {
        blocker.update();
    }
}
