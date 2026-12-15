package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.testPose;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretCORRECTION_RATIO;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMANUAL_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.List;

public class CalibrateTurret extends OpMode {
    Follower follower;
    Turret turret;
    List<LynxModule> allHubs;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        turret = new Turret(hardwareMap, testPose, Alliance.BLUE);

        follower.setPose(testPose);
        turret.resetEncoder();
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        ManualDrive.driveOrHold(follower,-gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);
        follower.update();
        Velocity velocity = follower.velocity();
        turret.update(follower.pose(), velocity.vx, velocity.vy);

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
    }
}
