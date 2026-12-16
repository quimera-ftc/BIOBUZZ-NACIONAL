package org.firstinspires.ftc.teamcode.robot.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.intakePower;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.limitAmps;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Subsystem;


public class Intake implements Subsystem {
    public DcMotorEx intakeBottom, intakeTop;
    public Servo agropecuaria ;
    Shooter2 shooter;


    public ElapsedTime timer = new ElapsedTime();
    public double alvoTicks = 2800;
    public double kP = 0.015;
    public double kV = 1.0/2800;
    public double agroUP = 1, agroDown = 0.66;

    public enum IntakeState {
        IDLE,
        COLLECTING,
        SPITTING,
        TOPSTOP

    }

    private IntakeState state = IntakeState.IDLE;
    public Intake(HardwareMap hardwareMap) {
        intakeBottom = hardwareMap.get(DcMotorEx.class, "ib");
        intakeTop = hardwareMap.get(DcMotorEx.class, "it");
        agropecuaria = hardwareMap.get(Servo.class,"agro");

        intakeBottom.setDirection(DcMotorEx.Direction.REVERSE);
        intakeTop.setDirection(DcMotorEx.Direction.REVERSE);
        agropecuaria.setDirection(Servo.Direction.REVERSE);

        shooter = new Shooter2(hardwareMap);
    }

    public void in() {
        if (state == IntakeState.IDLE || state == IntakeState.SPITTING) state = IntakeState.COLLECTING;
        else state = IntakeState.IDLE;
    }


    public void spit() {
        if (state == IntakeState.IDLE || state == IntakeState.COLLECTING) state = IntakeState.SPITTING;
        else state = IntakeState.IDLE;
    }

    public void toggle() {
        if (state == IntakeState.IDLE) {
            state = IntakeState.COLLECTING;
        } else if (state == IntakeState.COLLECTING || state == IntakeState.SPITTING) {
            state = IntakeState.IDLE;
        }
    }
    public IntakeState getState() {
        return state;
    }

    private boolean watchingAmps() {
        if (Math.max(intakeBottom.getCurrent(CurrentUnit.AMPS),
                intakeTop.getCurrent(CurrentUnit.AMPS)) > limitAmps && timer.milliseconds() > 350) {
            return true;
        } else {
            return false;
        }

    }
    public void agroUP(){
        agropecuaria.setPosition(agroUP);
    }
    public void agroDown(){
        agropecuaria.setPosition(agroDown);
    }

    public double readError() {
        double erro = 0;
        erro = (alvoTicks - readVelocity());
        return erro;
    }
    public Command intakeon(){
     return  instant(this::in);
    }
    public Command intakeStop(){
        return  instant(()-> state = IntakeState.IDLE);
    }
    public Command agroup(){
        return instant(this::agroup);
    }
    public Command agrodown(){
        return  instant(this::agrodown);
    }





    public double readVelocity() {
        return intakeTop.getVelocity();
    }


    public void update() {

        switch (state){
            case SPITTING:
                intakeBottom.setPower(-intakePower);
                intakeTop.setPower(-intakePower);
                break;
            case COLLECTING:
                if (watchingAmps() && shooter.isIntakeTop) {
                    state = IntakeState.TOPSTOP;
                }
                else {
                    intakeBottom.setPower(intakePower);
                    intakeTop.setPower((alvoTicks * kV) + (readError() * kP));
                }
                break;
            case IDLE:
                timer.reset();
                intakeBottom.setPower(0);
                intakeTop.setPower(0);
                break;
            case TOPSTOP:
                intakeBottom.setPower(1);
                intakeTop.setPower(0);

        }
    }
}
