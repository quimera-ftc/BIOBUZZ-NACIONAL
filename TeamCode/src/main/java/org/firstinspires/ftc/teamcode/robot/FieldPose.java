package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class FieldPose {
    private static PoseFactory p = PoseFactory.degrees();

    public static Pose storedPose = null;
    public static final Pose testPose = p.of(132.50001499387955, 132.31041629181967, 270);
    public static final Pose resetPose = p.of(135.14, 103.32, 180);
    public static final Pose topNestBLUE = p.of(84, 88,0);
    public static final Pose bottomNestBLUE = p.of(84, 53.3,0);
    public static final Pose topNestRED = p.of(57.5, 88,0);
    public static final Pose bottomNestRED = p.of(57.5, 53.3, 0);

    public static void store(Pose pose) {
        storedPose = pose;
    }
}
