package org.firstinspires.ftc.teamcode.opmodes.blue;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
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
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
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
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.6368, 132.607, 0);
    private final Pose sTARTTOCOLLECT = poseFactory.of(132.8628, 120.6676, 90);
    private final Pose sTARTTOCOLLECTControl = poseFactory.of(110.8782, 94.8408, 0);
    private final Pose cOLLECTTOSHOOT2Start = poseFactory.of(132.8628, 130.6676, 0);
    private final Pose cOLLECTTOSHOOT2 = poseFactory.of(100.7472, 123.4412, 0);
    private final Pose sHOOT2TOCOLLECT2Start = poseFactory.of(100.7472, 123.4412, 0);
    private final Pose sHOOT2TOCOLLECT2 = poseFactory.of(123.4009, 93.4523, 0);
    private final Pose cOLLECT2TOSHOOT3Start = poseFactory.of(127.4009, 95.4523, 0);
    private final Pose cOLLECT2TOSHOOT3 = poseFactory.of(100.9689, 123.4888, 0);
    private final Pose sHOOT3TOPARKStart = poseFactory.of(100.9689, 123.4888, 0);
    private final Pose sHOOT3TOPARK = poseFactory.of(131.9959, 50.8463, 0);


    public Path STARTTOCOLLECT() {
        return Paths.curve(start, sTARTTOCOLLECTControl, sTARTTOCOLLECT).linear(start, sTARTTOCOLLECT);
    }

    public Path COLLECTTOSHOOT2() {
        return Paths.line(cOLLECTTOSHOOT2Start, cOLLECTTOSHOOT2).linear(cOLLECTTOSHOOT2Start, cOLLECTTOSHOOT2);
    }

    public Path SHOOT2TOCOLLECT2() {
        return Paths.line(sHOOT2TOCOLLECT2Start, sHOOT2TOCOLLECT2).linear(sHOOT2TOCOLLECT2Start, sHOOT2TOCOLLECT2);
    }

    public Path COLLECT2TOSHOOT3() {
        return Paths.line(cOLLECT2TOSHOOT3Start, cOLLECT2TOSHOOT3).linear(cOLLECT2TOSHOOT3Start, cOLLECT2TOSHOOT3);
    }

    public Path SHOOT3TOPARK() {
        return Paths.line(sHOOT3TOPARKStart, sHOOT3TOPARK).linear(sHOOT3TOPARKStart, sHOOT3TOPARK);
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        intake = new Intake(hardwareMap);
        shooter = new Shooter2(hardwareMap, intake);
        turret = new Turret(hardwareMap, start, Alliance.BLUE, follower);

        turret.resetEncoder();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        currentPoseLocal = follower.pose();

        turret.update();
        shooter.update();
        intake.update();
        shooter.setAlvo(RobotConfig.ALVO_TPS);

        FieldPose.store(follower.pose());
    }

    @Override
    public void start() {
        Scheduler.schedule(routine());
    }

    public Command routine() {
        return parallel(
            sequential(
                waitMs(1500),
                shooter.shootPP(),
                parallel(
                        follow(follower, STARTTOCOLLECT()),
                        intake.intakeon()
                ),
                intake.intakeStop(),
                follow(follower, COLLECTTOSHOOT2()),
                waitMs(10000),
                shooter.shootPP(),
                parallel(
                        follow(follower, SHOOT2TOCOLLECT2()),
                        intake.intakeon()
                ),
                intake.intakeStop(),
                follow(follower, COLLECT2TOSHOOT3()),
                shooter.shootPP(),
                follow(follower, SHOOT3TOPARK())
        ),
                turret.autoaim()
        );
    }

}
