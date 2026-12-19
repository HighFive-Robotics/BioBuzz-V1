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
                break;
            case Green:
                servo.setPosition(0.5);
                break;
            case Purple:
                servo.setPosition(0.722);
                break;
            case Blue:
                servo.setPosition(0.611);
                break;
            case Red:
                servo.setPosition(0.29);
                break;
            case Yellow:
                servo.setPosition(0.388);
                break;
        }
    }

    @Override
    public void update() {
        servo.update();
    }
}
