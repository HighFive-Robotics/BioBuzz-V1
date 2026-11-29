package org.firstinspires.ftc.teamcode.core.Util.utils;

public class Globals {
    public static boolean isAuto = true;
    public static boolean isSampleAuto = false;
    public static double voltage = 12.0;//always a usable value, see setVoltage
    public static double lastVoltageReading = Double.NaN;
    public static boolean lastVoltageReadingValid = false;

    /**
     * Stores a voltage sensor reading, keeping the previous value if the sensor did not return a real
     * one. A failed or momentarily disconnected sensor reports 0, and everything downstream either
     * divides by this value or scales the drive model with it, so letting a 0 through turns one bad
     * read into infinite motor power or an exception thrown out of the control loop.
     */
    public static void setVoltage(double reading) {
        lastVoltageReading = reading;
        lastVoltageReadingValid = Double.isFinite(reading) && reading > 1;
        if (lastVoltageReadingValid) voltage = reading;
    }
}
