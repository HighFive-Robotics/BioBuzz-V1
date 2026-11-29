package org.firstinspires.ftc.teamcode.Core.Util.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.AsymmetricMotionProfiler;

public class HighServo {

    public enum RunMode {
        MotionProfiler,
        Standard,
        ContinuousRotation,
    }

    public Servo servo;
    public CRServo CRServo;
    public AnalogInput analogInput;
    private final AsymmetricMotionProfiler motionProfiler = new AsymmetricMotionProfiler(1, 1, 1);
    private double targetPosition, targetPositionMotionProfile, currentPosition, lastPosition = -1;
    private final double epsilon = 1e-5;
    public boolean useAnalogInput = false, atTarget = false;
    private double error = epsilon, voltage, minPosition = 0, maxPosition = 1, minVoltage = 0, maxVoltage = 3.3;
    private double power, lastPower = -2;
    private boolean inInit = true;
    public ElapsedTime timer = new ElapsedTime();
    public double time = -1;

    public RunMode runMode;

    /**
     * This constructor is used just for the ContinuousRotation runMode,
     * where you don't need an initial position.
     *
     * @param CRServo gives the ContinuousRotation servo we will work with
     * @param runMode gives the runMode ( ContinuousRotation )
     */
    public HighServo(CRServo CRServo, RunMode runMode, boolean isAuto) {
        this.CRServo = CRServo;
        this.runMode = runMode;
        if(isAuto){
            inInit = false;
        }
    }

    /**
     * This constructor is used for the MotionProfiler or Standard runModes,
     * where you need an initial position.
     *
     * @param servo           gives the servo we will work with
     * @param runMode         gives the runMode ( MotionProfiler or Standard )
     * @param initialPosition gives the init position of the servo
     * @param isAuto    knows if the servo should init or not
     */
    public HighServo(Servo servo, RunMode runMode, double initialPosition, boolean isAuto) {
        this.servo = servo;
        this.runMode = runMode;
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        if (runMode == RunMode.MotionProfiler) {
            initialPosition = Range.clip(initialPosition, 0, 1);
            lastPosition = initialPosition;
            motionProfiler.setMotion(initialPosition, initialPosition);
        }
        setInitialPosition(initialPosition, isAuto);
    }

    /**
     * This constructor is for when we want to use the analog input
     * of the servo.
     *
     * @param servo           gives the servo we will work with
     * @param analogInput     this is the analog input of the axon servo,
     *                        using this you must use this method
     *                        setAnalogInputCoefficients();
     * @param runMode         gives the runMode
     * @param initialPosition gives the init position of the servo
     * @param isAuto    knows if the servo should init or not
     */
    public HighServo(Servo servo, AnalogInput analogInput, RunMode runMode, double initialPosition, boolean isAuto) {
        this.servo = servo;
        this.analogInput = analogInput;
        useAnalogInput = true;
        this.runMode = runMode;
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        if (runMode == RunMode.MotionProfiler) {
            initialPosition = Range.clip(initialPosition, 0, 1);
            lastPosition = initialPosition;
            motionProfiler.setMotion(initialPosition, initialPosition);
        }
        setInitialPosition(initialPosition, isAuto);
    }

    /**
     * This method is called to set the initial position on the servo in constructors.
     * For MotionProfiler and Standard runModes we set the init position.
     * For the ContinuousRotation runMode we don't set any power for init.
     *
     * @param position     gives the init position of the servo
     * @param isAutonomous knows if the servo should init or not
     */
    private void setInitialPosition(double position, boolean isAutonomous) {
        position = Range.clip(position, 0, 1);
        targetPosition = position;
        targetPositionMotionProfile = position;
        if (isAutonomous) {
            inInit = false;
            this.currentPosition = position;
            servo.setPosition(targetPosition);
            lastPosition = targetPosition;
        }
    }

    public void initFinished(){
        inInit = false;
    }

    /**
     * This method is called just for the MotionProfiler runMode
     * so we can set the coefficients needed for the motion profiler
     *
     * @param maxVelocity  gives the max velocity that the motion
     *                     profiler is allowed to reach
     * @param acceleration gives the acceleration which defines how
     *                     quickly the system speeds up from rest to
     *                     max velocity
     * @param deceleration gives the deceleration which determines how
     *                     quickly the system slows down before reaching
     *                     the target position
     */
    public void setMotionProfilerCoefficients(double maxVelocity, double acceleration, double deceleration) {
        motionProfiler.setCoefficients(maxVelocity, acceleration, deceleration);
    }

    /**
     * This method is called to set the position on the servo, only for Motion Profiler and Standard runModes.
     * For MotionProfiler runMode we set the target position using motionProfiler.setMotion().
     * For Standard runMode we simply set the target position.
     *
     * @param position gives the wanted position of the servo
     */
    public void setPosition(double position) {
        position = Range.clip(position, 0, 1);
        switch (runMode) {
            case MotionProfiler:
                if(!inInit){
                    targetPosition = position;
                    targetPositionMotionProfile = position;
                    motionProfiler.setMotion(lastPosition, targetPositionMotionProfile);
                }
                break;
            case Standard:
                targetPosition = position;
                break;
        }
        atTarget = false;
    }

    /**
     * This method is called only for Motion Profiler and Standard runModes,to set the position on the
     * servo, while also using a time to determine if the servo reached the wanted position.
     * For MotionProfiler runMode we set the target position using motionProfiler.setMotion();
     * For Standard runMode we simply set the target position.
     *
     * @param position gives the wanted position of the servo
     * @param time     the time after the servo thinks that it reached the target position
     */
    public void setPosition(double position, double time) {
        setPosition(position);
        if(!inInit){
            this.time = time;
            timer.reset();
        }
    }

    /**
     * This method is called when we use the analog input so we can set the coefficients needed
     * for the calculatePose() method.
     *
     * @param error       gives the error that we accept
     * @param minVoltage  gives the minimum voltage that can be read from the analog input
     * @param maxVoltage  gives the maximum voltage that can be read from the analog input
     * @param minPosition gives the minimum position the servo can take
     * @param maxPosition gives the maximum position the servo can take
     */
    public void setAnalogInputCoefficients(double error, double minVoltage, double maxVoltage, double minPosition, double maxPosition) {
        this.error = error;
        this.minVoltage = minVoltage;
        this.maxVoltage = maxVoltage;
        this.minPosition = minPosition;
        this.maxPosition = maxPosition;
    }

    /**
     * This method is used to calculate the position of the axon servo,
     * reading the voltage and calculating the position.
     *
     * @param voltage this is the voltage read from the analog input.
     * @return this method returns the position of the servo.
     */
    private double calculatePose(double voltage) {
        return Range.clip(Range.scale(voltage, minVoltage, maxVoltage, minPosition, maxPosition), minPosition, maxPosition);
    }


    /**
     * @return this method returns the wanted target position
     */
    public double getTarget() {
        return targetPosition;
    }

    /**
     * @return this method returns the voltage read from the analog input
     */
    public double getVoltage() {
        return voltage;
    }

    /**
     * @return this method returns true if the servo is at the desired position or false if not
     */
    public boolean atTarget() {
        return atTarget;
    }

    /**
     * This method is used to set the power given to the ContinuousRotation Servo
     *
     * @param power gives the power the servo should have
     */
    public void setPower(double power) {
        this.power = Range.clip(power, -1, 1);
    }

    /**
     * @return this method returns the power that the ContinuousRotation Servo currently has
     */
    public double getPower() {
        return power;
    }

    /**
     * This method updates the servo status based on the current runMode:
     * For MotionProfiler runMode, it gets the target position from the MotionProfiler and sets the
     * servo position accordingly.
     * For Standard runMode, it sets the servo position only if it's not already on that position (the
     * target position differs from the last position by more than epsilon).
     * For ContinuousRotation, it updates the servo power only if it has changed since the last update.(the
     * target position differs from the last position by more than epsilon).
     * If analog input is true, it reads the voltage, calculates the current position, and decides if
     * the servo reached the target position within an error margin.
     * It also marks if the servo reached the target position if the timer exceeds the allowed time.
     */
    public void update() {
        if (timer.milliseconds() >= time && time != -1) {
            atTarget = true;
            time = -1;
        }
        if (useAnalogInput) {
            voltage = analogInput.getVoltage();
            currentPosition = calculatePose(voltage);
            if (Math.abs(targetPosition - currentPosition) <= error) {
                atTarget = true;
            }
        }
        switch (runMode) {
            case MotionProfiler:
                if(!inInit) {
                    targetPositionMotionProfile = motionProfiler.getPosition();
                    servo.setPosition(targetPositionMotionProfile);
                    lastPosition = targetPositionMotionProfile;
                }
                break;
            case Standard:
                if(!inInit) {
                    if (Math.abs(targetPosition - lastPosition) >= epsilon) {
                        servo.setPosition(targetPosition);
                        lastPosition = targetPosition;
                    }
                }
                break;
            case ContinuousRotation:
                if(!inInit){
                    if (Math.abs(power - lastPower) >= epsilon) {
                        CRServo.setPower(power);
                        lastPower = power;
                    }
                }
                break;
        }
    }
}