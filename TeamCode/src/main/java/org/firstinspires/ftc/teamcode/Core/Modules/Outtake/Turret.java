package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.angleRadiansConstant;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.encoderResolutionHalf;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.maxTurretPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.minTurretPose;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.ticksTolerance;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighEncoder;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;


public class Turret implements Module {

    public HighServo turret;
    public HighEncoder encoder;
    public Constants.Color allianceColor;
    ElapsedTime timerCorrection = new ElapsedTime();

    //-170 170
    //0.025 0.975

    private double currentAngle, targetAngle, lastTargetAngle = 0, angleOffset = 0, angleOffsetGears = 0;
    private double ticks, velocity, targetTicks, position;

    public Turret(HardwareMap hw, DcMotorEx motor, double initPosition, boolean isAuto){
        turret = new HighServo(hw.get(Servo.class, Constants.DeviceNames.turretServoName),
                HighServo.RunMode.Standard, initPosition, isAuto);
        encoder = new HighEncoder(motor, false);
        timerCorrection.reset();
    }

    public void setTargetAngleFromPose(Pose turretPose, Pose goalPose){
            targetAngle = Math.atan2(goalPose.getX(DistanceUnit.CM) - turretPose.getX(DistanceUnit.CM),goalPose.getY(DistanceUnit.CM) - turretPose.getY(DistanceUnit.CM));
            targetAngle = targetAngle - turretPose.getHeading(AngleUnit.RADIANS);
            setTarget(targetAngle);
    }

    /** This method makes sure that our angle is in the range of [-π,π].
     * @param angle This is the angle that we will wrap around.
     * @return this is the value of the angle in the [-π,π] range.
     */
    public double wrapAroundAngle(double angle){
        while(angle < -Math.PI){
            angle += 2 * Math.PI;
        }
        while(angle > Math.PI){
            angle -= 2 * Math.PI;
        }
        return angle;
    }

    public double calculateAngleFromTicks(double ticks){
        return ticks * Math.PI / encoderResolutionHalf;
    }

    public double calculateTargetTicksFromAngle(double angle){
        return angle * encoderResolutionHalf / Math.PI;
    }

    public void setTarget(double targetInRadians){
        targetInRadians = targetInRadians + angleOffset + angleOffsetGears;
        this.targetAngle = wrapAroundAngle(targetInRadians);
        targetAngle = Range.clip(targetAngle, -angleRadiansConstant, angleRadiansConstant);
        targetTicks = calculateTargetTicksFromAngle(targetAngle);
    }

    public void setTargetDegrees(double target){
        target = Math.toRadians(target) + angleOffset + angleOffsetGears;
        this.targetAngle = wrapAroundAngle(target);
        targetAngle = Range.clip(targetAngle, -angleRadiansConstant, angleRadiansConstant);
        targetTicks = calculateTargetTicksFromAngle(targetAngle);
    }

    public void setOffset(double offsetInRadians){
        angleOffset = offsetInRadians;
    }

    public void setOffsetGears(double offsetInRadians){
        angleOffsetGears = offsetInRadians;
    }

    public void resetOffsetGears(){
        angleOffsetGears = 0;
    }

    public void setOffsetDegrees(double offset){
        angleOffset = Math.toRadians(offset);
    }

    public void addOffset(double offsetInRadians){
        angleOffset += offsetInRadians;
    }

    public void addOffsetGears(double offsetInRadians){
        angleOffsetGears += offsetInRadians;
    }

    public void addOffsetDegrees(double offset){
        angleOffset += Math.toRadians(offset);
    }

    public double getOffset(){
        return angleOffset;
    }

    public double getTicks(){
        return ticks;
    }

    public double getError(){
        return targetTicks - ticks;
    }

    public double getCurrentAngle(){
        return currentAngle;
    }

    public double getCurrentAngleDegrees(){
        return Math.toDegrees(currentAngle);
    }

    public boolean atTarget(){
        return Math.abs(targetTicks - ticks) <= ticksTolerance;
    }

    public double getTarget(){
        return targetAngle;
    }

    public double getTargetDegrees(){
        return Math.toDegrees(targetAngle);
    }

    public void reset(){
        lastTargetAngle = 0;
        angleOffsetGears = 0;
        angleOffset = 0;
        encoder.resetEnc();
    }

    public void start(){
        turret.start();
    }

    @Override
    public void update() {
        ticks = encoder.getCurrentPosition();
        velocity = encoder.getRawVelocity();
        currentAngle = wrapAroundAngle(calculateAngleFromTicks(ticks));
        if(Math.abs(targetAngle - lastTargetAngle) >= 0.005){
            lastTargetAngle = targetAngle;
            position = Range.scale(targetAngle, -angleRadiansConstant,angleRadiansConstant,minTurretPose,maxTurretPose);
            turret.setPosition(position);
        }
        /*if(velocity <= 20 && !atTarget() && getError() <= 100 && timerCorrection.milliseconds() >= 150){
            angleOffsetGears = Range.clip(calculateAngleFromTicks(getError()), -angleRadiansConstant,angleRadiansConstant);
            addOffsetGears(angleOffsetGears);
            setTarget(lastTargetAngle);
            timerCorrection.reset();
        }*/
        turret.update();
    }
}