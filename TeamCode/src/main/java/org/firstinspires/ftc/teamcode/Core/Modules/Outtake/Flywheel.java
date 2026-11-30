package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.curveDistanceM;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.curveRpm;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.curveSlope;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kA;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kD;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kI;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kP;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kS;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kV;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.maxAccelerationRpmS;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.motorReversed;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.ticksPerMotorRev;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.tolerance;

import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.VelocityPID;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighEncoder;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Interpolation;

public class Flywheel implements Module {

    private final HighMotor motor;
    private final HighEncoder encoder;
    private final VelocityPID pid = new VelocityPID(kP, kI, kD, kS, kV, kA, maxAccelerationRpmS);
    private double targetRpm = 0, rpm = 0;

    public Flywheel(HardwareMap hardwareMap) {
        DcMotorEx lowMotor = hardwareMap.get(DcMotorEx.class, Constants.DeviceNames.flywheelMotorName);
        lowMotor.setDirection(motorReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        lowMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lowMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor = new HighMotor(lowMotor);
        encoder = new HighEncoder(lowMotor);
    }

    public static double rpmForDistance(double distance) {
        return Interpolation.hermite(curveDistanceM, curveRpm, curveSlope, distance);
    }

    public static boolean inCurveRange(double distance) {
        return Interpolation.inRange(curveDistanceM, distance);
    }

    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
        pid.setTarget(targetRpm);
    }

    public void setTargetByDistance(double distance) {
        rpm = rpmForDistance(distance);
        targetRpm = rpm;
        pid.setTarget(targetRpm);
    }

    private double calculatePower() {
        pid.setKPID(new double[]{kP, kI, kD});
        pid.setKFF(new double[]{kS, kV, kA});
        pid.setMaxAcceleration(maxAccelerationRpmS);
        pid.setTolerance(tolerance);
        return pid.calculate(rpm, targetRpm);
    }

    public double readRpm() {
        return Math.abs(encoder.getRawVelocity()) / ticksPerMotorRev * 60;
    }

    public boolean atTarget() {
        return pid.atTarget();
    }


    public double getRpm() {
        return rpm;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getPower() {
        return motor.getPower();
    }

    @Override
    public void update() {
        rpm = readRpm();
        motor.setPower(calculatePower());
        motor.update();
    }
}