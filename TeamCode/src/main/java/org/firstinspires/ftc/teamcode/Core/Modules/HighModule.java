package org.firstinspires.ftc.teamcode.Core.Modules;

public abstract class HighModule{
    public double power;
    public double target, position, voltage;
    public void setTarget(double target) {

    }

    public void setTarget(double target, double time) {

    }

    public boolean atTarget() {
        return false;
    }

    public double getTarget() {
        return 0;
    }

    public abstract void update();
}