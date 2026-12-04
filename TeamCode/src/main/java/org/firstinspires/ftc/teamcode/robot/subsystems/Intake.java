package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.intakePower;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.Subsystem;

public class Intake implements Subsystem {
    DcMotorEx motor;

    private enum State {
        IDLE,
        COLLECTING,
        SPITTING

    }

    private State state = State.IDLE;
    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setDirection(DcMotorEx.Direction.REVERSE);
    }
    public void in() {
        state = State.COLLECTING;
    }

    public void off() {
        state = State.IDLE;
    }

    public void spit() {
        state = State.SPITTING;
    }

    public void toggle() {
        if (state == State.IDLE) {
            state = State.COLLECTING;
        } else if (state == State.COLLECTING || state == State.SPITTING) {
            state = State.IDLE;
        }
    }
    public void update() {

        switch (state){
            case SPITTING:
                motor.setPower(-intakePower);
                break;
            case COLLECTING:
                motor.setPower(intakePower);
                break;
            case IDLE:
                motor.setPower(0);
                break;
        }
    }
}
