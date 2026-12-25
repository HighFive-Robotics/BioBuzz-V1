package org.firstinspires.ftc.teamcode.Core.Modules.Outtake;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kA;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kD;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kI;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kP;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kS;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.kV;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.OuttakeConstants.FlywheelConstants.maxAccelerationRpmS;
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

public class Flywheel implements Module {

    private final HighMotor motorLeft, motorRight;
    private final HighEncoder encoder;
    private final VelocityPID pid = new VelocityPID(kP, kI, kD, kS, kV, kA, maxAccelerationRpmS);
    private double targetRpm = 0, rpm = 0;

    public Flywheel(HardwareMap hardwareMap) {
        DcMotorEx lowMotor = hardwareMap.get(DcMotorEx.class, Constants.DeviceNames.flywheelMotorNameLeft);
        lowMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        lowMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lowMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorLeft = new HighMotor(lowMotor);
        motorRight = new HighMotor(hardwareMap.get(DcMotorEx.class,Constants.DeviceNames.flywheelMotorNameRight));
        motorRight.motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motorRight.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        encoder = new HighEncoder(lowMotor, false);
    }

    public static double rpmForDistance(double distance) {
        if(distance >= 140 && distance <= 230){
            return 5 * distance + 2400;
        }
        return 3100;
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
        return encoder.getRawVelocity() / ticksPerMotorRev * 60;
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
        return motorLeft.getPower();
    }

    public HighMotor getMotorLeft(){
        return motorLeft;
    }

    public HighMotor getMotorRight(){
        return motorRight;
    }

    @Override
    public void update() {
        rpm = readRpm();
        motorLeft.setPower(calculatePower());
        motorRight.setPower(calculatePower());
        motorLeft.update();
        motorRight.update();
    }
}