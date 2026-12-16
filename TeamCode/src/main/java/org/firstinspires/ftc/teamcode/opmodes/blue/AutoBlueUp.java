package org.firstinspires.ftc.teamcode.opmodes.blue;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

@Autonomous
public class AutoBlueUp extends OpMode {

    private Follower follower;

    Turret turret;
    Shooter2 shooter;
    Intake intake;
    Pose currentPoseLocal;
    private final PoseFactory p = PoseFactory.degrees();

    Pose startPose = p.of(86.06466512702079, 134.1431469720298, 0);
    Pose collect1 = p.of(136.79337962962962, 130.47106481481478, 90);
    Pose shoot2 = p.of(118.01981481481482, 22.932870370370395, 72);
    Pose wait = p.of(103.64675925925927,19.032638888888886, 260);
    Pose collect2 = p.of(103.64675925925927, 14.032638888888886, 270);
    Pose shoot3 = p.of(114.01981481481482, 17.932870370370395, 70);
    Pose collect3 = p.of(129.0388888888889, 97.13055555555556, 0);
    Pose shoot4 = p.of(104.5462962962963, 125.4074074074074, 300);
    Pose park = p.of(132.12685185185188, 51.289675925925924, 270);


    public Path START_TO_COLLECT1() {
        return curve(startPose, p.of(135.94, 96.9, 0),collect1).linear(startPose, collect1);
    }
    public Path COLLECT1_TO_SHOOT2() {
        return line(collect1, shoot2).linear(collect1, shoot2);
    }
    public Path SHOOT2_TO_WAIT() {
        return line(shoot2, wait).linear(shoot2, wait);
    }
    public Path WAIT_TO_COLLECT2() {
        return line(wait, collect2).linear(wait, collect2);
    }
    public Path COLLECT2_TO_SHOOT3() {
        return line(collect2, shoot3).linear(collect2, shoot3);
    }
    public Path SHOOT3_TO_COLLECT3() {
        return curve(shoot3, p.of(111.42245370370371, 67.38194444444444, 70),collect3).linear(shoot3, collect3);
    }
    public Path COLLECT3_TO_SHOOT4() {
        return line(collect3, shoot4).linear(collect3, shoot4);
    }
    public Path SHOOT4_TO_PARK() {
        return line(shoot4, park).linear(shoot4, park);
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);



    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        currentPoseLocal = follower.pose();

    }

    @Override
    public void start() {
        Scheduler.schedule(routine());

    }

    public Command routine() {
        return parallel(
                follow(follower, START_TO_COLLECT1()),
                follow(follower, COLLECT1_TO_SHOOT2()),
                follow(follower, SHOOT2_TO_WAIT()),
                follow(follower, WAIT_TO_COLLECT2()),
                follow(follower, COLLECT2_TO_SHOOT3()),
                follow(follower, SHOOT3_TO_COLLECT3()),
                follow(follower, COLLECT3_TO_SHOOT4()),
                follow(follower, SHOOT4_TO_PARK())

        );
    }

}
