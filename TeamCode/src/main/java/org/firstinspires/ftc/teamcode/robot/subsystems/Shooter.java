package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.Subsystem;

public class Shooter implements Subsystem {
    public DcMotorEx rightShooter, leftShooter;
    ShooterState state = ShooterState.IDLE;
    public enum ShooterState {
        IDLE,
        SHO0TING
    }

    public Shooter(HardwareMap hardwareMap) {
        rightShooter = hardwareMap.get(DcMotorEx.class, "rs");
        leftShooter = hardwareMap.get(DcMotorEx.class, "ls");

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


    }

    private void powerDown() {
        rightShooter.setPower(0);
        leftShooter.setPower(0);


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
