package org.firstinspires.ftc.teamcode.Core.Util.Hardware;

import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.DRIVE_REFERENCE_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants.MecanumChassisConstants.SWITCH_FROM_STATIC_TO_KINETIC_FRICTION;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

public class HighMotor {

    public enum RunMode {
        Standard,
        Time,
    }

    public RunMode runMode = RunMode.Standard;
    public DcMotorEx motor;
    private double lastPower = -2, power;
    public double multiplier = 1.0;
    private final double epsilon = 1e-5;
    private double minPowerToOvercomeStaticFriction = 0.0;
    private double minPowerToOvercomeKineticFriction = 0.0;
    ElapsedTime timer = new ElapsedTime();
    private double time = -1;
    private long lastZeroTime = 0;


    public HighMotor(DcMotorEx motor) {
        this(motor, 1);
    }

    public HighMotor(DcMotorEx motor, double multiplier) {
        this.motor = motor;
        this.multiplier = multiplier;

        MotorConfigurationType motorConfigurationType = motor.getMotorType().clone();
        motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
        motor.setMotorType(motorConfigurationType);

        minPowerToOvercomeStaticFriction = 0.0;
        minPowerToOvercomeKineticFriction = 0.0;
        lastZeroTime = System.currentTimeMillis();
    }

    public void setMinimumPowerToOvercomeStaticFriction(double value) {
        minPowerToOvercomeStaticFriction = value;
    }

    public void setMinimumPowerToOvercomeKineticFriction(double value) {
        minPowerToOvercomeKineticFriction = value;
    }

    public double getMinimumPowerToOvercomeStaticFriction() {
        return minPowerToOvercomeStaticFriction;
    }

    public double getMinimumPowerToOvercomeKineticFriction() {
        return minPowerToOvercomeKineticFriction;
    }

    public void setPowerCompensated(double power) {
        runMode = RunMode.Standard;
        time = -1;
        power = power * multiplier;
        if (lastPower == 0) {
            lastZeroTime = System.currentTimeMillis();
        }
        power = Range.clip(power, -1.0, 1.0);
        double coefficientPowerDistribution = (System.currentTimeMillis() > SWITCH_FROM_STATIC_TO_KINETIC_FRICTION + lastZeroTime ? minPowerToOvercomeKineticFriction : minPowerToOvercomeStaticFriction) * (DRIVE_REFERENCE_VOLTAGE / Globals.voltage);
        power *= (1 - coefficientPowerDistribution);
        power = power + coefficientPowerDistribution * Math.signum(power);
        this.power = Range.clip(power, -1.0, 1.0);
    }

    public void setPowerCompensatedSmooth(double power) {
        runMode = RunMode.Standard;
        time = -1;
        power = Range.clip(power * multiplier, -1.0, 1.0);
        double k = 0.7;
        if (lastPower == 0) {
            lastZeroTime = System.currentTimeMillis();
        }
        if (power == 0) {
            this.power = 0;
            return;
        }
        power = Range.clip(power, -1.0, 1.0);
        double coefficientPowerDistribution = (System.currentTimeMillis() > SWITCH_FROM_STATIC_TO_KINETIC_FRICTION + lastZeroTime ? minPowerToOvercomeKineticFriction : minPowerToOvercomeStaticFriction) * (DRIVE_REFERENCE_VOLTAGE / Globals.voltage);
        power *= (1 - coefficientPowerDistribution);
        power = power + coefficientPowerDistribution * Math.signum(power);
        if(lastPower == -2){
            power = power * k + this.power * (1 - k);
        } else {
            power = power * k + this.lastPower * (1 - k);
        }
        this.power = Range.clip(power, -1.0, 1.0);
    }

    public void setPowerForced(double power) {
        runMode = RunMode.Standard;
        time = -1;
        power = Range.clip(power * multiplier, -1.0, 1.0);
        this.power = power;
        if (power == 0)
            lastZeroTime = System.currentTimeMillis();
        if (Math.abs(power - lastPower) >= epsilon) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public void setPower(double power) {
        runMode = RunMode.Standard;
        time = -1;
        power = power * multiplier;
        this.power = Range.clip(power, -1.0, 1.0);
        if (power == 0)
            lastZeroTime = System.currentTimeMillis();
    }

    public void setPower(double power, double time){
        runMode = RunMode.Time;
        power = power * multiplier;
        this.power = Range.clip(power, -1.0, 1.0);
        if(this.time == -1){
            timer.reset();
        }
        this.time = time;
    }

    public double getPower() {
        return power;
    }

    public void update() {
        switch(runMode){
            case Standard:
                if (Math.abs(power - lastPower) >= epsilon) {
                    motor.setPower(power);
                    lastPower = power;
                }
                break;
            case Time:
                if (Math.abs(power - lastPower) >= epsilon) {
                    motor.setPower(power);
                    lastPower = power;
                }
                if(timer.milliseconds() >= time && power != 0 && time != -1){
                    motor.setPower(0);
                    lastPower = 0;
                    power = 0;
                    time = -1;
                }
                break;
        }

        if (power == 0) {
            lastZeroTime = System.currentTimeMillis();
        }
    }
}