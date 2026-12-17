package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.resetPose;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.ALVO_TPS;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretCORRECTION_RATIO;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMANUAL_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.FieldPose;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.ServoBlocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.List;

public abstract class TeleOpBase extends OpMode {

    Follower follower;
    Intake intake;
    Shooter2 shooter;
    Turret turret;
    ServoBlocker blocker;
    boolean isFlower = false;

    Pose startPose = new Pose(132.6505617977528, 133.92247191011242, Math.toRadians(270));
    List<LynxModule> allHubs;

    protected Pose sparePose() {
        return startPose;
    }
    protected abstract Alliance alliance();
    protected abstract boolean fromAuto();

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }



        follower.manual(-gamepad1.left_stick_y, -gamepad1.right_stick_x, -gamepad1.left_stick_x);
        follower.update();
        Velocity velocity = follower.velocity();
        turret.update();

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


        if (gamepad1.options) {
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

        if (gamepad1.right_trigger_pressed) {
            shooter.setAlvo(ALVO_TPS);
            blocker.notBlocking();
            if (shooter.atSpeed()) {
                intake.in();
            }
        } else {
            shooter.stop();
            blocker.blocking();
            intake.shooting(false);
        }

        intake.update();
        shooter.update();
    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower  = Constants.createTeleOp(hardwareMap);
        intake    = new Intake(hardwareMap);
        shooter   = new Shooter2(hardwareMap, intake);
        turret    = new Turret(hardwareMap, sparePose(), Alliance.BLUE, follower);
        blocker   = new ServoBlocker(hardwareMap);

        if (fromAuto()) {
            Pose lastPose = FieldPose.storedPose;

            if (lastPose == null) {
                follower.setPose(startPose);
            } else {
                follower.setPose(lastPose);
            }
        } else {
            turret.resetEncoder();
            follower.setPose(startPose);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        blocker.blocking();
    }

    @Override
    public void start() {
        turret.setMode(Turret.Mode.TRACKING);
    }
}
