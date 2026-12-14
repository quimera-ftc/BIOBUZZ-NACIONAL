package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.Subsystem;

public class Shooter implements Subsystem {
    public DcMotorEx rightShooter, leftShooter;
    public Servo blocker;
    ShooterState state = ShooterState.IDLE;
    public enum ShooterState {
        IDLE,
        SHO0TING
    }

    public Shooter(HardwareMap hardwareMap) {
        rightShooter = hardwareMap.get(DcMotorEx.class, "rs");
        leftShooter = hardwareMap.get(DcMotorEx.class, "ls");
        blocker = hardwareMap.get(Servo.class, "blocker");

        rightShooter.setDirection(DcMotorEx.Direction.FORWARD);
        leftShooter.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public void shoot() {
        state = ShooterState.SHO0TING;
    }
    public void stop() {
        state = ShooterState.IDLE;
    }
    public double getTPS() {
        return (rightShooter.getVelocity() + leftShooter.getVelocity()) / 2;
    }

    private void powerUp() {
        rightShooter.setPower(1);
        leftShooter.setPower(1);

        notBlocking();
    }

    private void powerDown() {
        rightShooter.setPower(0);
        leftShooter.setPower(0);

        blocking();
    }

    private void blocking() {
        blocker.setPosition(1);
    }
    private void notBlocking() {
        blocker.setPosition(0);
    }

    @Override
    public void update() {

        switch (state) {

            case SHO0TING:
                powerUp();
                break;

            case IDLE:
                powerDown();
                break;
        }
    }
}
