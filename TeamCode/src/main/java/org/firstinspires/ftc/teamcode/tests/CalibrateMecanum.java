package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.lang.reflect.Constructor;

@TeleOp
public class CalibrateMecanum extends OpMode {
    Follower follower;
    DcMotorEx fl,fr,rl,rr;
    @Override
    public void init() {
        fl = hardwareMap.get(DcMotorEx.class,"fl");
        fr = hardwareMap.get(DcMotorEx.class,"fr");
        rl = hardwareMap.get(DcMotorEx.class,"rl");
        rr = hardwareMap.get(DcMotorEx.class,"rr");

        follower = Constants.createTeleOp(hardwareMap);
    }

    boolean frontLeft = false, frontRight = false, rearLeft = false, rearRight = false;
    @Override
    public void loop() {

        follower.manual(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        follower.update();

        if (gamepad1.a) {
            fr.setPower(1);
        } else fr.setPower(0);
        if (gamepad1.b) {
            fl.setPower(1);
        } else fl.setPower(0);
        if (gamepad1.x) {
            rl.setPower(1);
        } else rl.setPower(0);
        if (gamepad1.y) {
            rr.setPower(1);
        } else rr.setPower(0);


    }
}
