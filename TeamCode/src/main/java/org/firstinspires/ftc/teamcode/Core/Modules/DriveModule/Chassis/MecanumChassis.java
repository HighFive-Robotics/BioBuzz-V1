package org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Chassis;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DRIVE_REFERENCE_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.leftBackMotorName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.leftFrontMotorName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.rightBackMotorName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DeviceNames.rightFrontMotorName;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.minPowerToOvercomeKineticFriction;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.minPowersToOvercomeStaticFriction;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.shouldReverseLeftBackMotor;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.shouldReverseLeftForwardMotor;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.shouldReverseHeadingPower;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.shouldReverseRightBackMotor;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.shouldReverseRightForwardMotor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.Modules.Module;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.CoolMotor;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

import java.util.Arrays;
import java.util.List;

public class MecanumChassis implements Module {
    public CoolMotor LFM, RFM, RBM, LBM;
    public List<CoolMotor> motors;
    ElapsedTime voltageTimer = new ElapsedTime();
    HardwareMap hardwareMap;
    boolean brake;
    double[] wheelSpeeds = new double[4];
    private double maxPower = 1;
    double driveMultiplier = 1;

    public MecanumChassis(HardwareMap hardwareMap, boolean brake) {
        this.brake = brake;
        this.hardwareMap = hardwareMap;
        LFM = new CoolMotor(hardwareMap.get(DcMotorEx.class, leftFrontMotorName), "left front motor");
        LBM = new CoolMotor(hardwareMap.get(DcMotorEx.class, leftBackMotorName), "left back motor");
        RFM = new CoolMotor(hardwareMap.get(DcMotorEx.class, rightFrontMotorName), "right front motor");
        RBM = new CoolMotor(hardwareMap.get(DcMotorEx.class, rightBackMotorName), "right back motor");
        //Set BOTH ways round, never just one: leaving the behaviour unset left it at whatever the SDK or
        //the robot configuration happened to default to, so the glide the robot actually made once the
        //power was cut was never guaranteed to be the glide the deceleration constants were measured
        //with. Whichever way this is set, it has to be the way the tuners measured
        DcMotor.ZeroPowerBehavior zeroPower = brake
                ? DcMotor.ZeroPowerBehavior.BRAKE
                : DcMotor.ZeroPowerBehavior.FLOAT;
        LFM.motor.setZeroPowerBehavior(zeroPower);
        LBM.motor.setZeroPowerBehavior(zeroPower);
        RBM.motor.setZeroPowerBehavior(zeroPower);
        RFM.motor.setZeroPowerBehavior(zeroPower);

        if (shouldReverseLeftBackMotor)
            LBM.motor.setDirection(DcMotorEx.Direction.REVERSE);
        if (shouldReverseRightForwardMotor)
            RFM.motor.setDirection(DcMotorEx.Direction.REVERSE);
        if (shouldReverseLeftForwardMotor)
            LFM.motor.setDirection(DcMotorEx.Direction.REVERSE);
        if (shouldReverseRightBackMotor)
            RBM.motor.setDirection(DcMotorEx.Direction.REVERSE);
        motors = Arrays.asList(LFM, LBM, RFM, RBM);

        Globals.setVoltage(hardwareMap.voltageSensor.iterator().next().getVoltage());
        voltageTimer.reset();
        setMinPowersToOvercomeFriction();
    }

    public void setMotorPowerForced(Vector input) {
        double heading = headingPower(input);
        wheelSpeeds[0] = input.getY() + input.getX() + heading;//LEFT FRONT
        wheelSpeeds[1] = input.getY() - input.getX() + heading;//LEFT BACK
        wheelSpeeds[2] = input.getY() - input.getX() - heading;//RIGHT FRONT
        wheelSpeeds[3] = input.getY() + input.getX() - heading;//RIGHT BACK

        double max = 1;
        for (double wheelSpeed : wheelSpeeds)
            max = Math.max(max, Math.abs(wheelSpeed));

        if (max > maxPower) {
            wheelSpeeds[0] = (wheelSpeeds[0] / max) * maxPower;
            wheelSpeeds[1] = (wheelSpeeds[1] / max) * maxPower;
            wheelSpeeds[2] = (wheelSpeeds[2] / max) * maxPower;
            wheelSpeeds[3] = (wheelSpeeds[3] / max) * maxPower;
        }

        for (int i = 0; i < 4; i++)
            motors.get(i).setPowerForced(wheelSpeeds[i]);
    }

    public void setMotorPowerSmooth(Vector input) {
        double heading = headingPower(input);
        wheelSpeeds[0] = input.getY() + input.getX() + heading;//LEFT FRONT
        wheelSpeeds[1] = input.getY() - input.getX() + heading;//LEFT BACK
        wheelSpeeds[2] = input.getY() - input.getX() - heading;//RIGHT FRONT
        wheelSpeeds[3] = input.getY() + input.getX() - heading;//RIGHT BACK

        double max = 1;
        for (double wheelSpeed : wheelSpeeds)
            max = Math.max(max, Math.abs(wheelSpeed));

        if (max > maxPower) {
            wheelSpeeds[0] = (wheelSpeeds[0] / max) * maxPower;
            wheelSpeeds[1] = (wheelSpeeds[1] / max) * maxPower;
            wheelSpeeds[2] = (wheelSpeeds[2] / max) * maxPower;
            wheelSpeeds[3] = (wheelSpeeds[3] / max) * maxPower;
        }

        for (int i = 0; i < 4; i++)
            motors.get(i).setTargetPowerSmooth(wheelSpeeds[i]);
    }

    public void setMotorPower(Vector input) {
        double heading = headingPower(input);
        wheelSpeeds[0] = input.getY() + input.getX() + heading;//LEFT FRONT
        wheelSpeeds[1] = input.getY() - input.getX() + heading;//LEFT BACK
        wheelSpeeds[2] = input.getY() - input.getX() - heading;//RIGHT FRONT
        wheelSpeeds[3] = input.getY() + input.getX() - heading;//RIGHT BACK

        double max = 1;
        for (double wheelSpeed : wheelSpeeds)
            max = Math.max(max, Math.abs(wheelSpeed));

        if (max > maxPower)
            for (int i = 0; i < 4; i++)
                wheelSpeeds[i] = (wheelSpeeds[i] / max) * maxPower;

        for (int i = 0; i < 4; i++)
            motors.get(i).setTargetPower(wheelSpeeds[i]);
    }

    private double headingPower(Vector input) {
        return input.getHeading() * (shouldReverseHeadingPower ? -1 : 1);
    }

    public void setMotorPower(double frontLeftPower, double backLeftPower, double frontRightPower, double backRightPower) {
        motors.get(0).setPowerForced(frontLeftPower);
        motors.get(1).setPowerForced(backLeftPower);
        motors.get(2).setPowerForced(frontRightPower);
        motors.get(3).setPowerForced(backRightPower);
    }

    public void resetMinPowersToOvercomeFriction() {
        if (motors.get(0).getMinimumPowerToOvercomeKineticFriction() == 0.0)
            return;

        for (CoolMotor m : motors) {
            m.setMinimumPowerToOvercomeStaticFriction(0.0);
            m.setMinimumPowerToOvercomeKineticFriction(0.0);
        }
    }

    public void setMinPowersToOvercomeFriction() {
        if (motors.get(0).getMinimumPowerToOvercomeKineticFriction() == minPowerToOvercomeKineticFriction)
            return;

        for (int i = 0; i < 4; i++) {
            motors.get(i).setMinimumPowerToOvercomeStaticFriction(minPowersToOvercomeStaticFriction[i]);
            motors.get(i).setMinimumPowerToOvercomeKineticFriction(minPowerToOvercomeKineticFriction);
        }
    }

    public void goAtMinimumPower() {
        for (int i = 0; i < 4; i++)
            motors.get(i).setPowerForced(Math.min(1, minPowersToOvercomeStaticFriction[i] * DRIVE_REFERENCE_VOLTAGE / Globals.voltage));
    }

    @Override
    public void update() {
        if (voltageTimer.milliseconds() >= 300) {
            Globals.setVoltage(hardwareMap.voltageSensor.iterator().next().getVoltage());
            voltageTimer.reset();
        }

        for (CoolMotor m : motors) {
            m.update();
        }
    }

    public void setMaxPower(double maxPower) {
        this.maxPower = maxPower;
    }

    public void setDriveMultiplier(double driveMultiplier) {
        this.driveMultiplier = driveMultiplier;
    }

    public double getDriveMultiplier() {
        return driveMultiplier;
    }
}
