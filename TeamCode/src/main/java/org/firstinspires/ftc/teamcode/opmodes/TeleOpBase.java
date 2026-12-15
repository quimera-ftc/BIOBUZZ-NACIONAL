package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.resetPose;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretCORRECTION_RATIO;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMANUAL_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.robocol.TelemetryMessage;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.List;

public abstract class TeleOpBase extends OpMode {

    Follower follower;
    Intake intake;
    Shooter2 shooter;
    Turret turret;
    boolean isVibrating = false;
    Pose startPose = new Pose(132.6505617977528, 133.92247191011242, Math.toRadians(270));
    List<LynxModule> allHubs;



    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        follower.manual(-gamepad1.left_stick_y, -gamepad1.right_stick_x, -gamepad1.left_stick_x);
        Velocity velocity = follower.velocity();
        turret.update(follower.pose(), velocity.vx, velocity.vy);
        follower.update();

        if(gamepad1.xWasPressed()) {
            isVibrating = !isVibrating;
        }

        if (isVibrating) {
            gamepad1.rumble(2000);
        } else {
            gamepad1.stopRumble();
        }

        if (gamepad1.leftStickButtonWasPressed() && gamepad1.rightStickButtonWasPressed()) {
            follower.setPose(resetPose);
        }

        if (gamepad1.aWasPressed()) {
            intake.in();
        }

        if (gamepad1.yWasPressed()) {
            intake.spit();
        }

        if (gamepad1.right_trigger_pressed) {
            shooter.setAlvo(1370);
        } else {
            shooter.setAlvo(0);
        }

        if (gamepad1.right_bumper) {
            turret.motor.setPower(1);
        } else if (gamepad1.left_bumper) {
            turret.setManualPower(-turretMANUAL_POWER);
        } else {
            turret.setManualPower(0);
        }
        if (gamepad1.dpadDownWasPressed()) {
            turret.setMode(turret.getMode() == Turret.Mode.MANUAL ? Turret.Mode.TRACKING : Turret.Mode.MANUAL);
        }
        if (gamepad1.dpad_right) {
            turret.correct(turretCORRECTION_RATIO);
        } else if (gamepad1.dpad_left) {
            turret.correct(-turretCORRECTION_RATIO);
        }

        intake.update();
        shooter.update();


        telemetry.addData("voltagem intake", intake.intakeBottom.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("timer", intake.timer.milliseconds());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("velocidade", follower.velocity());
        telemetry.addData("ta vibrano?", isVibrating);
//        telemetry.addData("RPM", shooter.getRPM());
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter2(hardwareMap, intake);
        turret = new Turret(hardwareMap, startPose, Alliance.BLUE);
        turret.resetEncoder();

        follower.setPose(startPose);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }
}
