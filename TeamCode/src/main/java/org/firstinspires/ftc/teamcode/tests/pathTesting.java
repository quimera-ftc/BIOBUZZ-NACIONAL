package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.FieldPose;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

@Autonomous
public class pathTesting extends OpMode {

    private Follower follower;

    Turret turret;
    Shooter2 shooter;
    Intake intake;
    Pose currentPoseLocal;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133, 132.4104, 270);
    private final Pose path1 = poseFactory.of(127.7326, 49.9535, 270);
    private final Pose path1Control1 = poseFactory.of(93.0244, 93.9406, 0);


    public Path path1() {
        return curve(start, path1Control1, path1).linear(start, path1);
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        turret = new Turret(hardwareMap, start, Alliance.BLUE, follower);
        turret.resetEncoder();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        follower.update();
        turret.update();
        FieldPose.store(follower.pose());
    }

    @Override
    public void start() {
        Scheduler.schedule(routine());
        turret.setMode(Turret.Mode.TRACKING);
    }

    public Command routine() {
        return sequential(
                follow(follower, path1())
        );
    }

}
