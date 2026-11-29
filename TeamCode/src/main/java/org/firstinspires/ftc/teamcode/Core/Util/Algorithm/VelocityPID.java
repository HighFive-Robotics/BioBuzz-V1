package org.firstinspires.ftc.teamcode.Core.Util.Algorithm;

public class VelocityPID {

    private double kP, kI, kD, kS, kV, kA;
    double[] kPID = {0,0,0}, kFF = {0,0,0};
    double[] coefficients = {0,0,0,0,0,0};
    private double maxAcceleration;

    private double target, velocity;

    private double error, prevError;

    private double acceleration, remainingRpmChange = 0, rampedTargetRpm, step;

    private double minIntegral, maxIntegral;

    private double lastTime, deltaTime;

    private double minOutput, maxOutput;

    public VelocityPID(double kP, double kI, double kD, double kS, double kV, double kA) {
        this(new double[]{kP, kI, kD}, new double[]{kS, kV, kA});
    }

    public VelocityPID(double kP, double kI, double kD, double kS, double kV, double kA, double currentVelocity, double target) {
        this(new double[]{kP, kI, kD}, new double[]{kS, kV, kA}, currentVelocity, target);
    }

    public VelocityPID(double[] kPID, double[] kFF) {
        this(kPID, kFF, 0, 0);
    }

    public VelocityPID(double[] kPID, double[] kFF, double currentVelocity, double target) {
        setKPID(kPID);
        setKFF(kFF);

        velocity = currentVelocity;
        target = this.target;

        minIntegral = -1.0;
        maxIntegral = 1.0;

        resetTime();
    }


    private void resetTime(){
        lastTime = 0;
        deltaTime = 0;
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

    private void setCoefficients() {
        coefficients[0] = kPID[0];
        coefficients[1] = kPID[1];
        coefficients[2] = kPID[2];
        coefficients[3] = kFF[0];
        coefficients[4] = kFF[1];
        coefficients[5] = kFF[2];
    }

    public void setKPID(double[] kPID) {
        this.kPID = kPID;
        setKPID();
    }

    public void setKFF(double[] kFF) {
        this.kFF = kFF;
        setKFF();
    }

    public void setP(double kP) { kP = this.kP; }
    public void setI(double kI) { kI = this.kI; }
    public void setD(double kD) { kD = this.kD; }
    public void setkS(double kS) { kS = this.kS; }
    public void setkV(double kV) { kV = this.kV; }
    public void setkA(double kA) { kA = this.kA; }

    public double getP() { return kP; }
    public double getI() { return kI; }
    public double getD() { return kD; }
    public double getkS() { return kS; }
    public double getkV() { return kV; }
    public double getkA() { return kA; }
}