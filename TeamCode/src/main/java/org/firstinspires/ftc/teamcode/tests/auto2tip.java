package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class auto2tip extends OpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose sTART = poseFactory.of(132.0563, 127.9, 90);
    private final Pose cOLLECTGARDEN = poseFactory.of(132.0563, 133.5, 90);
    private final Pose sHOOTBOTTOM = poseFactory.of(94.6036, 20.095, -90);
    private final Pose sHOOTBOTTOMControl1 = poseFactory.of(100.0056, 112.6865, 0);
    private final Pose sHOOTBOTTOMControl2 = poseFactory.of(141.5, 32.6273, 0);
    private final Pose sHOOTBOTTOMSegment1Start = poseFactory.of(94.6036, 20.095, 90);
    private final Pose sHOOTBOTTOMSegment1End = poseFactory.of(94.6036, 20.095, 270);
    private final Pose sHOOTBOTTOMSegment3Start = poseFactory.of(94.6036, 20.095, -89.7373);
    private final Pose sHOOTBOTTOMSegment3End = poseFactory.of(94.6036, 20.095, 270);
    private final Pose cOLLECTFLOWER = poseFactory.of(94.6, 17.8, -90.0359);
    private final Pose cOLLECTFLOWER2 = poseFactory.of(128, 94.5802, 0);
    private final Pose cOLLECTFLOWER2Control1 = poseFactory.of(90.5993, 37.0361, 0);
    private final Pose cOLLECTFLOWER2Control2 = poseFactory.of(141.5, 5.1101, 0);
    private final Pose cOLLECTFLOWER2Control3 = poseFactory.of(88.2976, 98.0272, 0);
    private final Pose cOLLECTFLOWER2Segment1Heading = poseFactory.of(128, 94.5802, 270);
    private final Pose cOLLECTFLOWER2Segment2Start = poseFactory.of(128, 94.5802, -90);
    private final Pose cOLLECTFLOWER2Segment2End = poseFactory.of(128, 94.5802, 0);
    private final Pose cOLLECTFLOWER2Segment3Heading = poseFactory.of(128, 94.5802, 0);
    private final Pose pARKStart = poseFactory.of(128, 94.5802, 0);
    private final Pose pARK = poseFactory.of(130.5681, 46.1349, 180);
    private final Pose pARKControl1 = poseFactory.of(111.9414, 93.3488, 0);
    private final Pose pARKControl2 = poseFactory.of(112.1168, 57.6734, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(2000),
                follow(follower, cOLLECTGARDEN()),
                follow(follower, sHOOTBOTTOM()),
                waitMs(2000),
                follow(follower, cOLLECTFLOWER()),
                waitMs(2000),
                follow(follower, cOLLECTFLOWER2()),
                follow(follower, pARK())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(sTART);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    public Path cOLLECTGARDEN() {
        return Paths.line(sTART, cOLLECTGARDEN).linear(sTART, cOLLECTGARDEN);
    }

    public Path sHOOTBOTTOM() {
        return Paths.curve(cOLLECTGARDEN, sHOOTBOTTOMControl1, sHOOTBOTTOMControl2, sHOOTBOTTOM).heading(Interpolator.piecewise().until(0.2344, Interpolator.linear(sHOOTBOTTOMSegment1Start, sHOOTBOTTOMSegment1End)).until(0.5368, Interpolator.tangent).until(1, Interpolator.linear(sHOOTBOTTOMSegment3Start, sHOOTBOTTOMSegment3End)));
    }

    public Path cOLLECTFLOWER() {
        return Paths.line(sHOOTBOTTOM, cOLLECTFLOWER).tangent();
    }

    public Path cOLLECTFLOWER2() {
        return Paths.curve(cOLLECTFLOWER, cOLLECTFLOWER2Control1, cOLLECTFLOWER2Control2, cOLLECTFLOWER2Control3, cOLLECTFLOWER2).heading(Interpolator.piecewise().until(0.1928, Interpolator.constant(cOLLECTFLOWER2Segment1Heading)).until(0.8058, Interpolator.linear(cOLLECTFLOWER2Segment2Start, cOLLECTFLOWER2Segment2End)).until(1, Interpolator.constant(cOLLECTFLOWER2Segment3Heading)));
    }

    public Path pARK() {
        return Paths.curve(pARKStart, pARKControl1, pARKControl2, pARK).linear(pARKStart, pARK);
    }
}
