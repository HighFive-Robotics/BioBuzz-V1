package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveAudienceCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveAudienceLeft;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveAudienceRight;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveFlowerCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveFlowerLeft;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.RedHiveFlowerRight;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.angleDegreesConstant;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.distanceXFromCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.distanceYFromCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.minimumErrorAngleForWalls;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleAudienceCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleAudienceLeft;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleAudienceRight;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleFlowerCenter;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleFlowerLeft;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.TurretConstants.targetAngleFlowerRight;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

public class Shooter implements Module {

    public Flywheel flywheel;
    public Turret turret;
    Pose turretPose = new Pose();

    public Shooter(HardwareMap hw, DcMotorEx motor, boolean isAuto){
        flywheel = new Flywheel(hw);
        turret = new Turret(hw,motor,0.5, isAuto);
    }

    public double getDistanceFromPose(Pose pose1, Pose pose2){
        return Math.hypot(pose1.getX(DistanceUnit.CM) - pose2.getX(DistanceUnit.CM),pose1.getY(DistanceUnit.CM) - pose2.getY(DistanceUnit.CM));
    }

    public double getAngleFromPose(Pose goalPose, Pose turretPose){
        return Math.atan2(goalPose.getX(DistanceUnit.CM) - turretPose.getX(DistanceUnit.CM),goalPose.getY(DistanceUnit.CM) - turretPose.getY(DistanceUnit.CM));
    }

    public void updateShooter(Pose RobotPose, boolean shouldUpdateTurret, Telemetry telemetry){
        double angleLeft, angleCenter, angleRight;
        double errorLeft, errorCenter, errorRight;
        turretPose = new Pose(RobotPose.getX(DistanceUnit.CM) - distanceXFromCenter, RobotPose.getY(DistanceUnit.CM) - distanceYFromCenter,DistanceUnit.CM, RobotPose.getHeading(AngleUnit.RADIANS), AngleUnit.RADIANS);
        if(turretPose.getX(DistanceUnit.CM) >= -160){
            angleLeft = getAngleFromPose(RedHiveAudienceLeft,turretPose);
            angleCenter = getAngleFromPose(RedHiveAudienceCenter, turretPose);
            angleRight = getAngleFromPose(RedHiveAudienceRight,turretPose);

            errorLeft = Math.abs(targetAngleAudienceLeft - angleLeft);
            errorCenter = Math.abs(targetAngleAudienceCenter - angleCenter);
            errorRight = Math.abs(targetAngleAudienceRight - angleRight);

            if(errorLeft <= minimumErrorAngleForWalls && errorLeft <= errorCenter){
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceLeft);
                }
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceLeft));
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceLeft));
            } else if(errorRight <= minimumErrorAngleForWalls && errorRight <= errorCenter){
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceRight);
                }
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceRight));
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceRight));
            } else {
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceCenter);
                }
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceCenter));
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceCenter));
            }
        } else if(turretPose.getX(DistanceUnit.CM) <= -180){
            angleLeft = getAngleFromPose(RedHiveFlowerLeft,turretPose);
            angleCenter = getAngleFromPose(RedHiveFlowerCenter, turretPose);
            angleRight = getAngleFromPose(RedHiveFlowerRight,turretPose);

            errorLeft = Math.abs(targetAngleFlowerLeft - angleLeft);
            errorCenter = Math.abs(targetAngleFlowerCenter - angleCenter);
            errorRight = Math.abs(targetAngleFlowerRight - angleRight);

            if(errorLeft <= minimumErrorAngleForWalls && errorLeft <= errorCenter){
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceLeft);
                }
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceLeft));
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceLeft));

            } else if(errorRight <= minimumErrorAngleForWalls && errorRight <= errorCenter){
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceRight);
                }
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceRight));
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceRight));
            } else {
                if(shouldUpdateTurret){
                    turret.setTargetAngleFromPose(turretPose,RedHiveAudienceCenter);
                }
                telemetry.addData("Dist: ", getDistanceFromPose(turretPose,RedHiveAudienceCenter));
                flywheel.setTargetByDistance(getDistanceFromPose(turretPose,RedHiveAudienceCenter));
            }
        }

    }

    public boolean atTarget(){
        return flywheel.atTarget();
    }

    public void start(){
        turret.start();
    }

    private boolean angleIsValid(double angle){
        return Math.abs(Math.toDegrees(angle)) <= angleDegreesConstant;
    }

    @Override
    public void update() {
        flywheel.update();
        turret.update();
    }
}
