package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class FieldPose {
    private static PoseFactory p = PoseFactory.degrees();

    public static Pose storedPose = null;
    public static final Pose testPose = p.of(133.00001499387955, 132.41041629181967, 270);
    public static final Pose resetPose = p.of(135.14, 103.32, 180);
    public static final Pose topNestBLUE = p.of(84, 87.8,0);
    public static final Pose bottomNestBLUE = p.of(82, 58.3,0);
    public static final Pose topNestRED = p.of(57.5, 84,0);
    public static final Pose bottomNestRED = p.of(57.5, 58.3, 0);
    public static final Pose topParkBLUE = p.of(132.12685185185188, 51.289675925925924, 270);
    public static final Pose bottomParkBLUE = p.of(129.45, 17.78, 90);

    public static void store(Pose pose) {
        storedPose = pose;
    }
}
