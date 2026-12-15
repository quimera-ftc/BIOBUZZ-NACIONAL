package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class ServoBlocker {

    Servo blocker;
    public ServoBlocker(HardwareMap hardwareMap) {
        blocker = hardwareMap.get(Servo.class, "blocker");

    }

    public void blocking() {
        blocker.setPosition(0.9);
    }
    public void notBlocking() {
        blocker.setPosition(0.1);
    }
}
