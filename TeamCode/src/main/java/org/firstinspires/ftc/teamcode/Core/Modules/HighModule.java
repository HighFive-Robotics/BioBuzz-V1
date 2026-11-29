package org.firstinspires.ftc.teamcode.Core.Modules;

public abstract class HighModule{
    public abstract void setTarget(double target);
    public abstract void setTarget(double target, double time);
    public abstract boolean atTarget();
    public abstract double getTarget();
    public abstract void update();
}