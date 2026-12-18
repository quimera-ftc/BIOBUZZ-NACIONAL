package org.firstinspires.ftc.teamcode.math;


import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretLimitSpin;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretOFFSET_X;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretOFFSET_Y;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

public final class QSOTMController {

    private QSOTMController() {
    }

    public static final double G_IN = 386.09;

    public static double DELTA_H = 30.0;
    public static double THETA_DEG = 56.0;
    public static double LATENCY = 0.07;
    public static int ITERATIONS = 5;

    public static final class ShotSolution {
        public final double fieldAngle;
        public final double turretAngle;
        public final double effectiveDist;
        public final double timeOfFlight;
        public final double exitSpeed;
        public final boolean descending;

        ShotSolution(double fieldAngle, double turretAngle, double effectiveDist,
                     double timeOfFlight, double exitSpeed, boolean descending) {
            this.fieldAngle = fieldAngle;
            this.turretAngle = turretAngle;
            this.effectiveDist = effectiveDist;
            this.timeOfFlight = timeOfFlight;
            this.exitSpeed = exitSpeed;
            this.descending = descending;
        }

        public double getFieldAngleDeg() {
            double d = Math.toDegrees(fieldAngle) % 360.0;
            return d < 0 ? d + 360.0 : d;
        }

        public double getTurretAngleDeg() {
            return Math.toDegrees(turretAngle);
        }

        public double getTurretCommandDeg() {
            double a = getTurretAngleDeg();
            return -Math.max(-turretLimitSpin, Math.min(a, turretLimitSpin));
        }
    }

    public static double wrap(double angle) {
        double tau = 2.0 * Math.PI;
        double a = (angle + Math.PI) % tau;
        if (a < 0)
            a += tau;
        return a - Math.PI;
    }

    private static Double tof(double d, double deltaH, double tanT, double g) {

        double radicand = d * tanT - deltaH;
        return radicand > 0 ? Math.sqrt(2.0 * radicand / g) : null;
    }

    public static ShotSolution solveShot(
            Pose pose, double vx, double vy, double omega, Pose goal,
            double pivotA, double pivotB,
            double deltaH, double theta,
            double latency, int iterations, double g) {

        double tanT = Math.tan(theta), cosT = Math.cos(theta), sinT = Math.sin(theta);

        double xp = pose.x() + vx * latency;
        double yp = pose.y() + vy * latency;
        double hp = pose.heading() + omega * latency;

        double c = Math.cos(hp), s = Math.sin(hp);
        double rx = pivotA * c - pivotB * s;
        double ry = pivotA * s + pivotB * c;
        double lx = xp + rx, ly = yp + ry;

        double Vx = vx - omega * ry;
        double Vy = vy + omega * rx;

        double Rx = goal.x() - lx, Ry = goal.y() - ly;

        Double tObj = tof(Math.hypot(Rx, Ry), deltaH, tanT, g);
        if (tObj == null)
            return null;
        double t = tObj;
        for (int i = 0; i < iterations; i++) {
            tObj = tof(Math.hypot(Rx - Vx * t, Ry - Vy * t), deltaH, tanT, g);
            if (tObj == null)
                return null;
            t = tObj;
        }

        double ex = Rx - Vx * t, ey = Ry - Vy * t;
        double dm = Math.hypot(ex, ey);
        double fieldAngle = Math.atan2(ey, ex);
        double turretAngle = wrap(fieldAngle - hp);

        double v0 = dm / (t * cosT);
        boolean descending = (v0 * sinT - g * t) < 0;

        return new ShotSolution(fieldAngle, turretAngle, dm, t, v0, descending);
    }

    public static ShotSolution solveShot(Pose pose, Velocity velocity, Pose goal) {
        return solveShot(pose, velocity.vx, velocity.vy, velocity.omega, goal,
                turretOFFSET_X, turretOFFSET_Y, DELTA_H, Math.toRadians(THETA_DEG),
                LATENCY, ITERATIONS, G_IN);
    }
}