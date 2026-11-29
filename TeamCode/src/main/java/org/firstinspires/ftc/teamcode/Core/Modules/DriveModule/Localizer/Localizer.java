package org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Localizer;

import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

public interface Localizer {

    void update();

    Vector getVelocity();

    Pose getPoseEstimate();

    Pose getPredictedPoseEstimate();

    void resetPosition(Pose startPose);

    void updateOnlyImu();

    Vector getGlideVector();

    Vector getRawVelocity();

    double getParallelEncPosRaw();

    double getPerpendicularEncPosRaw();
}
