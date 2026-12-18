package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.testPose;
import static org.firstinspires.ftc.teamcode.robot.FieldPose.topNestBLUE;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretCORRECTION_RATIO;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMANUAL_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.math.QSOTMController;
import org.firstinspires.ftc.teamcode.math.TurretController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.List;

@TeleOp
public class CalibrateTurret extends OpMode {
    Follower follower;
    Turret turret;
    List<LynxModule> allHubs;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.createTeleOp(hardwareMap);
        turret = new Turret(hardwareMap, testPose, Alliance.BLUE, follower);

        follower.setPose(testPose);
        turret.resetEncoder();
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

//        ManualDrive.driveOrHold(follower,-gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);
        follower.manual(-gamepad1.left_stick_y, -gamepad1.right_stick_x, -gamepad1.left_stick_x);
        follower.update();
        Velocity velocity = follower.velocity();
        turret.update();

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

//        QSOTMController.Status status = QSOTMController.solve(TurretController.getTurretPose(follower.pose()), topNestBLUE, velocity.vx, velocity.vy, QSOTMController.TrajectoryMode.AUTO, solution);
//
//        double aimAngle = solution.aimAngleDegrees;
//        if (status != QSOTMController.Status.OK) {
//            aimAngle = turret.getDistanceToTarget();
//        }
        double aimAngle = Double.NaN;
        QSOTMController.ShotSolution solution = QSOTMController.solveShot(follower.pose(), velocity, turret.getTrackingPose());
        if (solution != null) {
            aimAngle = solution.getTurretCommandDeg();

        }
        telemetry.addData("qsotm aim angle", aimAngle);
        telemetry.addData("ticks", turret.motor.getCurrentPosition());
        telemetry.addData("aligned", turret.aligned());
        telemetry.addData("error", turret.getDistanceToTarget());
        telemetry.addData("abs angle", turret.getAbsoluteAngle());
        telemetry.addData("target angle", TurretController.computeTargetAngle(follower.pose(), turret.getTrackingPose()));
        telemetry.addData("raw angle", turret.getRawAngle());
        telemetry.addData("distance limits", turret.getDistanceLimits());
    }
}
