package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HardwareList {

    private final HardwareMap hm;
    public HardwareList(HardwareMap hardwareMap) {
        hm = hardwareMap;
    }

    public DcMotorEx getFrontLeft() {
        return hm.get(DcMotorEx.class,"fl");
    }
    public DcMotorEx getFrontRight() {
        return hm.get(DcMotorEx.class,"fr");
    }
    public DcMotorEx getRearLeft() {
        return hm.get(DcMotorEx.class,"rr");
    }
    public DcMotorEx getRearRight() {
        return hm.get(DcMotorEx.class,"rl");
    }
}
