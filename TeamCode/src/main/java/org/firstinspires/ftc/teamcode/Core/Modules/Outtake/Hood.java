package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.curveDistanceM;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.curveHoodDeg;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.curveSlope;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.maxHoodDeg;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.minHoodDeg;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.servoPosAtMaxHood;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.HoodConstants.servoPosAtMinHood;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Interpolation;

public class Hood implements Module {

    private final HighServo servo;
    private double targetDegree, targetPosition;

    public Hood(HardwareMap hardwareMap, double initPosition, boolean isAuto) {
        servo = new HighServo(hardwareMap.get(Servo.class, Constants.DeviceNames.hoodServoName),
                HighServo.RunMode.Standard, initPosition, isAuto);
        targetPosition = initPosition;
        targetDegree = degreeToServoPosition(initPosition);
    }

    public void setHoodDegrees(double degree) {
        targetDegree = Range.clip(degree, minHoodDeg, maxHoodDeg);
        targetPosition = degreeToServoPosition(targetDegree);
        servo.setPosition(targetPosition);
    }

    public void setHoodDegrees(double degree, double time) {
        targetDegree = Range.clip(degree, minHoodDeg, maxHoodDeg);
        targetPosition = degreeToServoPosition(targetDegree);
        servo.setPosition(targetPosition, time);
    }


    public static double distanceToDegrees(double distance) {
        return Interpolation.hermite(curveDistanceM, curveHoodDeg, curveSlope, distance);
    }

    public static boolean inCurveRange(double distance) {
        return Interpolation.inRange(curveDistanceM, distance);
    }

    public static double degreeToServoPosition(double degree) {
        return Range.scale(degree, minHoodDeg, maxHoodDeg, servoPosAtMinHood, servoPosAtMaxHood);
    }

    public double getTargetHoodDegree() {
        return targetDegree;
    }
    public double getTargetHoodPosition() {
        return targetPosition;
    }

    public boolean atTarget() {
        return servo.atTarget;
    }

    public void start() {
        servo.start();
    }

    @Override
    public void update() {
        servo.update();
    }
}