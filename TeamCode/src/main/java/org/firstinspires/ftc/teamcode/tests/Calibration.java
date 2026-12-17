package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.robot.FieldPose.testPose;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@TeleOp(name="CALIBRATION")
public class Calibration extends TeleOpBase {
    @Override
    protected Pose sparePose() {
        return testPose;
    }

    @Override
    protected boolean fromAuto() {
        return false;
    }

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
