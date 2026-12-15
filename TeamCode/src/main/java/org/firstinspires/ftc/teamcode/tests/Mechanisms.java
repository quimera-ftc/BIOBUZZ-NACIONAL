package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.resetPose;
import static org.firstinspires.ftc.teamcode.robot.FieldPose.testPose;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.ALVO_TPS;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretCORRECTION_RATIO;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMANUAL_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.List;

@TeleOp
public class Mechanisms extends OpMode {
    Follower follower;
    Intake intake;
    Shooter2 shooter;
    Turret turret;
    boolean isFlower = false;


    List<LynxModule> allHubs;
    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }



        follower.manual(-gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);
        follower.update();
        Velocity velocity = follower.velocity();
        turret.update(follower.pose(), velocity.vx, velocity.vy);

        int sas = hardwareMap.appContext.getResources().getIdentifier(
                "faaah",
                "raw",
                hardwareMap.appContext.getPackageName()
        );

        if (isFlower) {
            intake.agroDown();
        } else {
            intake.agroUP();
        }

        if (gamepad1.xWasPressed() && sas != 0) {
            SoundPlayer.getInstance().startPlaying(hardwareMap.appContext, sas);
        }


        if (gamepad1.leftStickButtonWasPressed() && gamepad1.rightStickButtonWasPressed()) {
            follower.setPose(resetPose);
        }

        if (gamepad1.aWasPressed()) {
            intake.in();
        }
        if(gamepad1.bWasPressed()) {
            isFlower =! isFlower;
        }


        if (gamepad1.yWasPressed()) {
            intake.spit();
        }

        if (gamepad1.right_trigger_pressed) {
            gamepad1.rumbleBlips(1000);
            shooter.setAlvo(ALVO_TPS);
            shooter.notBlocking();
        } else {
            shooter.blocking();
            shooter.setAlvo(0);
        }

        if (gamepad1.right_bumper) {
            turret.setManualPower(turretMANUAL_POWER);
        } else if (gamepad1.left_bumper) {
            turret.setManualPower(-turretMANUAL_POWER);
        }

        if (gamepad1.dpadUpWasPressed()) {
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
        telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("velocidade", follower.velocity());
        telemetry.addData("dist limite", turret.getDistanceLimits());
        telemetry.addData("agro: ", isFlower);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter2(hardwareMap, intake);
        turret = new Turret(hardwareMap, testPose, Alliance.BLUE);
        turret.resetEncoder();

        follower.setPose(testPose);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void start() {
        turret.setMode(Turret.Mode.MANUAL);
    }
}
