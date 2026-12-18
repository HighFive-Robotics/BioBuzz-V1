package org.firstinspires.ftc.teamcode.Core.Modules;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Util.Hardware.HighServo;
import org.firstinspires.ftc.teamcode.Core.Util.Utils.Constants;

public class Led implements Module{

    HighServo servo;

    public Led(HardwareMap hw){
        servo = new HighServo(hw.get(Servo.class, Constants.DeviceNames.ledName),
                HighServo.RunMode.Standard, 0, true);
    }

    public void setColor(Constants.Color color){
        switch (color){
            case None:
                servo.setPosition(0);
            case Green:
                servo.setPosition(0.5);
            case Purple:
                servo.setPosition(0.722);
            case Blue:
                servo.setPosition(0.611);
            case Red:
                servo.setPosition(0.277);
            case Yellow:
                servo.setPosition(0.388);
        }
    }

    @Override
    public void update() {
        servo.update();
    }
}
