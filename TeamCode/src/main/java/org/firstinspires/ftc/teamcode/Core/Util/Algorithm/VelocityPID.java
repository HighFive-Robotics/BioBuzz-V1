package org.firstinspires.ftc.teamcode.Core.Util.Algorithm;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.Util.Utils.Globals;

public class VelocityPID {

    private double kP, kI, kD, kS, kV, kA;
    double[] kPID = {0,0,0}, kFF = {0,0,0};
    private double maxAcceleration = 0;

    private double target, velocity, tolerance = 45;

    private double error, errorAcceleration, totalError, prevError;

    private double rampedTargetRpm;

    private double minIntegral = -200, maxIntegral = 200;

    private double lastTime, deltaTime;

    private double minOutput = -1, maxOutput = 1;

    public VelocityPID(double kP, double kI, double kD, double kS, double kV, double kA, double maxAcceleration) {
        this(new double[]{kP, kI, kD}, new double[]{kS, kV, kA}, maxAcceleration);
    }

    public VelocityPID(double kP, double kI, double kD, double kS, double kV, double kA, double currentVelocity, double target, double maxAcceleration) {
        this(new double[]{kP, kI, kD}, new double[]{kS, kV, kA}, currentVelocity, target, maxAcceleration);
    }

    public VelocityPID(double[] kPID, double[] kFF, double maxAcceleration) {
        this(kPID, kFF, 0, 0,maxAcceleration);
    }

    public VelocityPID(double[] kPID, double[] kFF, double currentVelocity, double target, double maxAcceleration) {
        reset();
        setKPID(kPID);
        setKFF(kFF);

        velocity = currentVelocity;
        this.target = target;
        rampedTargetRpm = target;
        this.maxAcceleration = maxAcceleration;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    public double getTolerance() {
        return tolerance;
    }

    public void setTarget(double target) {
        this.target = target;
    }

    public double getTarget() {
        return target;
    }

    public double getRampedTargetRpm() {
        return rampedTargetRpm;
    }


    public boolean atTarget() {
        return Math.abs(target - velocity) <= tolerance;
    }

    public double getError() {
        return target - velocity;
    }

    public double getErrorPID() {
        return error;
    }

    public double calculate(){
        return calculate(velocity);
    }

    public double calculate(double currentVelocity){
        velocity = currentVelocity;
        prevError = error;

        double currentTime = (double) System.nanoTime() / 1E9;
        if (lastTime == 0) lastTime = currentTime;
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;

        double remainingRpmChange = target - rampedTargetRpm;
        double acceleration = 0;

        if (Math.abs(deltaTime) > 1E-6) {
            double step = Range.clip(remainingRpmChange, -maxAcceleration * deltaTime, maxAcceleration * deltaTime);
            acceleration = step / deltaTime;
            rampedTargetRpm += step;
            error = rampedTargetRpm - velocity;
            errorAcceleration = (error - prevError) / deltaTime;
        } else {
            error = rampedTargetRpm - velocity;
            errorAcceleration = 0;
        }

        double feedforward = Math.signum(rampedTargetRpm) * kS + kV * rampedTargetRpm + kA * acceleration;
        totalError += deltaTime * error;
        totalError = totalError < minIntegral ? minIntegral : Math.min(maxIntegral, totalError);
        double pid = kP * error + kD * errorAcceleration + kI * totalError;

        return Range.clip((pid+feedforward) * 13 / Globals.voltage, minOutput,maxOutput);
    }

    public double calculate(double currentVelocity, double target){
        setTarget(target);
        return calculate(currentVelocity);
    }

    public void setMinMaxOutputs(double minOutput, double maxOutput){
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    public void setMaxAcceleration(double maxAcceleration){
        this.maxAcceleration = maxAcceleration;
    }

    public double getMaxAcceleration(){
        return maxAcceleration;
    }

    public void reset(){
        lastTime = 0;
        deltaTime = 0;
        prevError = 0;
        error = 0;
        totalError = 0;
    }

    private void setKPID() {
        kP = kPID[0];
        kI = kPID[1];
        kD = kPID[2];
    }
    private void setKFF() {
        kS = kFF[0];
        kV = kFF[1];
        kA = kFF[2];
    }

    public void setKPID(double[] kPID) {
        this.kPID = kPID;
        setKPID();
    }

    public void setKFF(double[] kFF) {
        this.kFF = kFF;
        setKFF();
    }

    public void setP(double kP) {
        this.kP = kP;
        kPID[0] = kP;
    }
    public void setI(double kI) {
        this.kI = kI;
        kPID[1] = kI;
    }
    public void setD(double kD) {
        this.kD = kD;
        kPID[2] = kD;
    }
    public void setkS(double kS) {
        this.kS = kS;
        kFF[0] = kS;
    }
    public void setkV(double kV) {
        this.kV = kV;
        kFF[1] = kV;
    }
    public void setkA(double kA) {
        this.kA = kA;
        kFF[2] = kA;
    }

    public double getP() { return kP; }
    public double getI() { return kI; }
    public double getD() { return kD; }
    public double getkS() { return kS; }
    public double getkV() { return kV; }
    public double getkA() { return kA; }
}