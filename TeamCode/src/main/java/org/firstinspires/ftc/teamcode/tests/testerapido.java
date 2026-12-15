package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystems.ServoBlocker;

@TeleOp
public class testerapido extends OpMode {

    DcMotorEx intakeBottom, intakeTop, turret, shooter;
    boolean isOn = false;
    Follower follower;
    ServoBlocker blocker;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        intakeBottom = hardwareMap.get(DcMotorEx.class, "ib");
        intakeTop = hardwareMap.get(DcMotorEx.class, "it");
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        blocker = new ServoBlocker(hardwareMap);


        intakeBottom.setDirection(DcMotorEx.Direction.REVERSE);
        intakeTop.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    @Override
    public void loop() {

        follower.manual(gamepad1.left_stick_y, -gamepad1.right_stick_x, -gamepad1.left_stick_x);

        if (isOn) {
            intakeBottom.setPower(1);
            intakeTop.setPower(1);
        } else {
            intakeBottom.setPower(0);
            intakeTop.setPower(0);
        }

        if (gamepad1.aWasPressed()) {
            isOn = !isOn;
        }

        if (gamepad1.right_bumper) {
            turret.setPower(0.25);
        } else if (gamepad1.left_bumper) {
            turret.setPower(-0.25);
        } else {
            turret.setPower(0);
        }
        if (gamepad1.right_trigger_pressed) {
            shooter.setPower(0.63);
        } else {
            shooter.setPower(0);
        }

        if (gamepad1.b) {
            blocker.blocking();
        }
        if (gamepad1.y) {
            blocker.notBlocking();
        }

       follower.update();
    }



}
