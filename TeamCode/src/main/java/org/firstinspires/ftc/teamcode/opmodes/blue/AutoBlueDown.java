package org.firstinspires.ftc.teamcode.opmodes.blue;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.google.blocks.ftcrobotcontroller.runtime.Block;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.FieldPose;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.ServoBlocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
@Autonomous
public class AutoBlueDown extends OpMode {
    Intake intake;
    Shooter2 shooter;
    Turret turret;
    Pose currentPoseLocal;
     private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private final Pose start = poseFactory.of(78.5051, 8.889, 90);
    private final Pose front = poseFactory.of(84.2638, 37.7648, 270);
    private final Pose collect = poseFactory.of(91.2753, 18.6634, 270);
//    private final Pose retune = poseFactory.of(91.3553, 30.4024, 270);
//    private final Pose shoot = poseFactory.of(81.1682, 17.5201, 90);
    private  final Pose stop = poseFactory.of(128.3807, 20.8196, 90);

    public Path START(){
        return line(start,front).linear(start,front);
    }
    public Path COLLECT(){
        return line(front,collect).linear(front,collect);
    }
//    public Path TURN(){return line(collect,retune).linear(collect,retune);}
//
//    public Path SHOOT() {
//        return line(retune, shoot).linear(retune, shoot);
//    }
    public Path FIM(){
        return line(collect,stop).linear(collect, stop);
    }



    public void init(){
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        intake = new Intake(hardwareMap);
        shooter = new Shooter2(hardwareMap, intake);
        turret = new Turret(hardwareMap, start, Alliance.BLUE, follower);
        turret.resetEncoder();
    }

    public void loop(){
        follower.update();
        Scheduler.execute();
        turret.update();
        shooter.update();
        intake.update();
        shooter.setAlvo(RobotConfig.ALVO_TPS);
        FieldPose.store(follower.pose());
        currentPoseLocal = follower.pose();
    }@Override
    public void start() {
        Scheduler.schedule(routine());

    }
    public Command routine() {
        return parallel(
                sequential(
                        waitMs(7000),
                        shooter.shootPP(),
                        follow(follower, START()),
                        parallel(
                                follow(follower, COLLECT()),
                               intake.intakeon()
                        ),
                        waitMs(3000),
                         intake.intakeStop(),
//                        follow(follower, TURN()),
//                        follow(follower,SHOOT()),
                         shooter.shootPP()),
                        follow(follower, FIM()),

                        turret.autoaim()

                );
    }

}
