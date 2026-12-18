package org.firstinspires.ftc.teamcode.math;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretLimitSpin;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretOFFSET_X;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretOFFSET_Y;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretTOLERANCE;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretkD;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretkI;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretkP;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretkS;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretkV;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;


public class TurretController {
    public static Pose getTurretPose(Pose currentPose) {
        double heading = currentPose.heading();

        double rotated_offsetX = turretOFFSET_X * Math.cos(heading) - turretOFFSET_Y * Math.sin(heading);
        double rotated_offsetY = turretOFFSET_X * Math.sin(heading) + turretOFFSET_Y * Math.cos(heading);

        double turret_x = currentPose.x() + rotated_offsetX;
        double turret_y = currentPose.y() + rotated_offsetY;

        return new Pose(turret_x, turret_y);
    }
    public static double calculatePower(double integral, double error, double filteredDerivative, double omega) {

        double pOut = turretkP * error;
        double iOut = turretkI * integral;
        double dOut = turretkD * filteredDerivative;
        double ffOut = turretkS * Math.signum(omega) + turretkV * -omega;


        double errorMagnitude = Math.abs(error);

        double kSFraction = Math.min(
                1.0,
                errorMagnitude / (2.0 * turretTOLERANCE)
        );

        double sOut = Math.signum(error) * turretkS * kSFraction;

        return pOut + iOut + dOut + sOut + ffOut;
    }
    public static double computeTargetAngle(Pose currentPose, Pose trackedPose) {

        Pose turretPose = TurretController.getTurretPose(currentPose);

        double globalDesiredAngle = Math.toDegrees(
                Math.atan2(trackedPose.y() - turretPose.y(), trackedPose.x() - turretPose.x())
        );


        double robotHeadingDeg = Math.toDegrees(currentPose.heading());

        double localDesiredAngle = globalDesiredAngle - robotHeadingDeg;

        double normalizedTarget = normalizeDegrees(localDesiredAngle);
        return -Range.clip(normalizedTarget, -turretLimitSpin, turretLimitSpin);
    }
    public static double normalizeDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    public static double clampToLimits(double angles) {
        return Range.clip(angles, -turretLimitSpin, turretLimitSpin);
    }
}
