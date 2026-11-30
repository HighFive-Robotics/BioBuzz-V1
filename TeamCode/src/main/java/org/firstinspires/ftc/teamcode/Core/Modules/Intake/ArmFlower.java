package org.firstinspires.ftc.teamcode.Core.Modules.Intake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.armLeftServoName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.armRightServoName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.ArmIntake.collectPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.IntakeConstants.ArmIntake.waitPose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Modules.HighModule;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;

public class ArmFlower extends HighModule {

    private final HighServo armServoLeft, armServoRight;
    private States state = States.None;
    private double target;
    private final double [] motionProfileCoefficientsGoingDown = {10, 6, 1};
    private final double [] motionProfileCoefficientsGoingUp = {10, 5, 1.5};

    public enum States {
        Collect,
        Wait,
        None
    }

    public ArmFlower(HardwareMap hardwareMap, double initPosition , boolean isAuto) {
        armServoLeft = new HighServo(hardwareMap.get(Servo.class , armLeftServoName),HighServo.RunMode.MotionProfiler , initPosition , isAuto);
        armServoRight = new HighServo(hardwareMap.get(Servo.class , armRightServoName),HighServo.RunMode.MotionProfiler , initPosition , isAuto);
        target = initPosition;
    }

    public void setState(States state) {
        this.state = state;
        switch (state){
            case Collect:
                setMotionCoefficients(motionProfileCoefficientsGoingDown);
                setTarget(collectPose);
                break;
            case Wait:
                setMotionCoefficients(motionProfileCoefficientsGoingUp);
                setTarget(waitPose);
                break;
        }
    }

    public void setState(States state, double time) {
        this.state = state;
        switch (state){
            case Collect:
                setTarget(collectPose, time);
                break;
            case Wait:
                setTarget(waitPose, time);
                break;

        }
    }

    @Override
    public void setTarget(double target) {
        this.target = target;
        armServoLeft.setPosition(target);
        armServoRight.setPosition(target);
    }

    @Override
    public void setTarget(double target, double time) {
        this.target = target;
        armServoLeft.setPosition(target,time);
        armServoRight.setPosition(target);
    }

    @Override
    public boolean atTarget() {
        return armServoLeft.atTarget();
    }

    @Override
    public double getTarget() {
        return target;
    }

    public States getState() {
        return state;
    }

    public HighServo getServoLeft() {
        return armServoLeft;
    }

    public HighServo getServoRight() {
        return armServoRight;
    }

    public void start() {
        armServoLeft.start();
        armServoRight.start();
    }

    @Override
    public void update() {
        armServoLeft.update();
        armServoRight.update();
    }

    public void setMotionCoefficients(double [] vector) {
        armServoLeft.setMotionProfilerCoefficients(vector[0], vector[1], vector[2]);
        armServoRight.setMotionProfilerCoefficients(vector[0], vector[1], vector[2]);
    }
}
