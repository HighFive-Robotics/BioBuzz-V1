package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.encoderTurretName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.encoderResolutionHalf;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.ticksTolerance;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighEncoder;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;


public class Turret implements Module {

    public HighServo turret;
    public HighEncoder encoder;
    public Constants.Color allianceColor;

    public enum States{
        Automated,
        Manual
    }

    private States state = States.Automated;

    private double currentAngle, targetAngle, lastTargetAngle = 0, angleOffset = 0;
    private double ticks, targetTicks;

    public Turret(HardwareMap hw, Constants.Color allianceColor, double initPosition, boolean isAuto){
        turret = new HighServo(hw.get(Servo.class, Constants.DeviceNames.turretServoName),
                HighServo.RunMode.Standard, initPosition, isAuto);
        encoder = new HighEncoder(hw.get(DcMotorEx.class, encoderTurretName), false);
        this.allianceColor = allianceColor;
    }

    /** This is the method that we will use to calculate the target angle of our turret.
     *  We use a simple formula based on the robot localization in the field, using trigonometry.
     *  We calculate the angle to 3 points of the goal, the corner and each wall and we see what point the shooter
     *  can be the most perpendicular. We do this by seeing what of this 3 points have the least error to their 3 ideal angles,
     *  this angles being 0, π/4 or π/2.
     * @param robotPose This is the pose of the robot, from which we use the x,y and heading.
     * @return this returns the target angle in Radians.
     */
    public double getTargetAngleFromDistance(Pose robotPose){
        /*double angleCorner, angleWallLeft, angleWallRight, angleWallUp;
        double errorCorner, errorWallLeft, errorWallRight, errorWallUp;
        if(allianceColor == Constants.Color.Blue){
            angleCorner = Math.atan2(BlueGoalCorner.getY() - robotPose.getY(), BlueGoalCorner.getX() - robotPose.getX());
            angleWallUp = Math.atan2(BlueGoalWallUp.getY() - robotPose.getY(), BlueGoalWallUp.getX() - robotPose.getX());
            angleWallLeft = Math.atan2(BlueGoalWallLeft.getY() - robotPose.getY(), BlueGoalWallLeft.getX() - robotPose.getX());

            errorCorner = Math.abs(3*Math.PI/4-angleCorner);
            errorWallUp = Math.abs(Math.PI/2-angleWallUp);
            errorWallLeft = Math.abs(Math.PI - angleWallLeft);

            if(errorWallLeft <= minimumErrorAngleForWalls && errorWallLeft <= errorCorner){
                return angleWallLeft - robotPose.getHeading();
            } else if(errorWallUp <= minimumErrorAngleForWalls && angleWallUp <= errorCorner){
                return angleWallUp - robotPose.getHeading();
            } else {
                return angleCorner - robotPose.getHeading();
            }
        } else {
            angleCorner = Math.atan2(RedGoalCorner.getY() - robotPose.getY(), RedGoalCorner.getX() - robotPose.getX());
            angleWallUp = Math.atan2(RedGoalWallUp.getY() - robotPose.getY(), RedGoalWallUp.getX() - robotPose.getX());
            angleWallRight = Math.atan2(RedGoalWallRight.getY() - robotPose.getY(), RedGoalWallRight.getX() - robotPose.getX());

            errorCorner = Math.abs(Math.PI/4-angleCorner);
            errorWallUp = Math.abs(Math.PI/2-angleWallUp);
            errorWallRight = Math.abs(angleWallRight);//Because the formula is 0 - angleWallRight

            if(errorWallRight <= minimumErrorAngleForWalls && errorWallRight <= errorCorner){
                return angleWallRight - robotPose.getHeading();
            } else if(errorWallUp <= minimumErrorAngleForWalls && angleWallUp <= errorCorner){
                return angleWallUp - robotPose.getHeading();
            } else {
                return angleCorner - robotPose.getHeading();
            }
        }*/
        return 0;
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
        targetInRadians = targetInRadians + angleOffset;
        this.targetAngle = wrapAroundAngle(targetInRadians);
        targetTicks = calculateTargetTicksFromAngle(targetAngle);
    }

    public void setTargetDegrees(double target){
        target = Math.toRadians(target) + angleOffset;
        this.targetAngle = wrapAroundAngle(target);
        targetTicks = calculateTargetTicksFromAngle(targetAngle);
    }

    public void setOffset(double offsetInRadians){
        angleOffset = offsetInRadians;
    }

    public void setOffsetDegrees(double offset){
        angleOffset = Math.toRadians(offset);
    }

    public void addOffset(double offsetInRadians){
        angleOffset += offsetInRadians;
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
        angleOffset = 0;
        encoder.resetEnc();
    }

    public void start(){
        turret.start();
    }

    @Override
    public void update() {
        ticks = encoder.getCurrentPosition();
        currentAngle = wrapAroundAngle(calculateAngleFromTicks(ticks));
        if(Math.abs(targetAngle - lastTargetAngle) >= 0.005){
            lastTargetAngle = targetAngle;
            ///
        }
        turret.update();
    }
}