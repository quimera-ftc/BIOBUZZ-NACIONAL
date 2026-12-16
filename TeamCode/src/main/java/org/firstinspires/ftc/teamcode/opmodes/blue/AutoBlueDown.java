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
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.ServoBlocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
@Autonomous
public class AutoBlueDown extends OpMode {
    Intake intake;
    Shooter2 shooter2;
    ServoBlocker blocker;
    Turret turret;
    PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private final Pose start = poseFactory.of(78.5051, 8.889, 90);
    private final Pose front = poseFactory.of(84.0673, 51.5217, 270);
    private final Pose collect = poseFactory.of(92.2579, 15.7155, 270);
    private final Pose retune = poseFactory.of(86.6386, 40.2288, 270);
    private final Pose shoot = poseFactory.of(81.1682, 17.5201, 90);
    private  final Pose stop = poseFactory.of(128.3807, 20.8196, 90);

    public com.pedropathing.paths.Path START(){
        return line(start,front).linear(start,front);
    }
    public com.pedropathing.paths.Path COLLECT(){
        return line(front,collect).linear(front,collect);
    }
    public com.pedropathing.paths.Path TURN(){return line(collect,retune).linear(collect,retune);}

    public com.pedropathing.paths.Path SHOOT() {
        return line(retune, shoot).linear(retune, shoot);
    }
    public Path FIM(){
        return line(shoot,stop).linear(shoot, stop);
    }



    public void init(){
        follower.setPose(start);
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter2 = new Shooter2(hardwareMap);
        turret = new Turret(hardwareMap, start, Alliance.BLUE, telemetry);
        blocker = new ServoBlocker(hardwareMap);
        turret.resetEncoder();
        follower.setPose(start);

    }

    public void loop(){
        follower.update();
        Scheduler.execute();
        intake.update();
        routine();

    }
    public Command routine() {
        return parallel(
                sequential(
                        waitMs(10000),
                        instant(() -> shooter2.shootPP(RobotConfig.ALVO_TPS)),

                        parallel(
                                follow(follower, START()),
                                instant(() -> intake.intakeon())
                        ),
                        follow(follower, COLLECT()),
                        waitMs(2000),

                        instant(() -> intake.intakeStop()),
                        follow(follower, TURN()),

                        follow(follower,SHOOT()),
                        instant(() -> shooter2.shootPP(shooter2.getMedidoTps())),

                        follow(follower, FIM())


                )
                );
    }

}
