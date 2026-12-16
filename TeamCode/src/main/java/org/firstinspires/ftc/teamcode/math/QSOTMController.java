package org.firstinspires.ftc.teamcode.math;

import com.pedropathing.math.Pose;

public final class QSOTMController {

    private QSOTMController() {
    }

    private static final double G = 386.09;
    private static final double LAUNCH_ANGLE_RAD = Math.toRadians(56.6);
    private static final double SIN_LAUNCH_ANGLE = Math.sin(LAUNCH_ANGLE_RAD);
    private static final double COS_LAUNCH_ANGLE = Math.cos(LAUNCH_ANGLE_RAD);
    private static final double COT_LAUNCH_ANGLE = COS_LAUNCH_ANGLE / SIN_LAUNCH_ANGLE;

    private static final double EXIT_HEIGHT = 26.0 / 2.54;
    private static final double TARGET_HEIGHT = 155.0 / 2.54;
    private static final double DELTA_HEIGHT = TARGET_HEIGHT - EXIT_HEIGHT;

    private static final double WHEEL_RADIUS = 3.7 / 2.54;
    private static final double MAX_FLIGHT_TIME = 3.0;

    private static final double TIME_TOLERANCE = 1e-8;
    private static final double DISTANCE_TOLERANCE = 1e-6;
    private static final double VERTICAL_VELOCITY_EPSILON = 1e-7;
    private static final double MIN_DISTANCE_EPSILON = 1e-12;

    private static final int SEARCH_STEPS = 64;
    private static final int MAX_BISECTION_ITERATIONS = 60;

    public enum Status {
        OK,
        NO_SOLUTION,
        INVALID_INPUT,
        NUMERICAL_FAILURE
    }

    public enum TrajectoryMode {
        ASCENDING,
        DESCENDING,
        AUTO
    }

    public enum TrajectoryType {
        NONE,
        ASCENDING,
        APEX,
        DESCENDING
    }

    public static final class Solution {
        public double flightTime = Double.NaN;
        public double requiredLaunchSpeed = Double.NaN;
        public double aimAngleRadians = Double.NaN;
        public double aimAngleDegrees = Double.NaN;
        public double interceptDistance = Double.NaN;
        public double verticalVelocityAtTarget = Double.NaN;
        public double horizontalVelocityAtTarget = Double.NaN;
        public double entryAngleRadians = Double.NaN;
        public double entryAngleDegrees = Double.NaN;
        public double residual = Double.NaN;
        public TrajectoryType trajectoryType = TrajectoryType.NONE;

        private void invalidate() {
            flightTime = Double.NaN;
            requiredLaunchSpeed = Double.NaN;
            aimAngleRadians = Double.NaN;
            aimAngleDegrees = Double.NaN;
            interceptDistance = Double.NaN;
            verticalVelocityAtTarget = Double.NaN;
            horizontalVelocityAtTarget = Double.NaN;
            entryAngleRadians = Double.NaN;
            entryAngleDegrees = Double.NaN;
            residual = Double.NaN;
            trajectoryType = TrajectoryType.NONE;
        }

        public double requiredMotorRpm(double transferFactor) {
            if (!Double.isFinite(transferFactor) || transferFactor <= 0.0
                    || !Double.isFinite(requiredLaunchSpeed)) {
                return Double.NaN;
            }

            double wheelSpeedPerRpm = 2.0 * Math.PI * WHEEL_RADIUS / 60.0;
            return requiredLaunchSpeed / (transferFactor * wheelSpeedPerRpm);
        }
    }

    public static Status solve(Pose shooter, Pose cell, double robotVx,
                               double robotVy, TrajectoryMode mode, Solution out) {

        if (out == null) {
            return Status.INVALID_INPUT;
        }
        out.invalidate();

        double shooterX, shooterY, targetX, targetY;

        shooterX = shooter.x();
        shooterY = shooter.y();
        targetX = cell.x();
        targetY = cell.y();
        double minEntryAngleRad = 0.0;
        double maxLaunchSpeed = 400.0;

        if (!Double.isFinite(shooterX) || !Double.isFinite(shooterY) || !Double.isFinite(targetX)
                || !Double.isFinite(targetY) || !Double.isFinite(robotVx) || !Double.isFinite(robotVy)
                || !Double.isFinite(minEntryAngleRad) || !Double.isFinite(maxLaunchSpeed) || mode == null) {
            return Status.INVALID_INPUT;
        }

        if (minEntryAngleRad < 0.0 || minEntryAngleRad >= Math.PI / 2.0 || maxLaunchSpeed <= 0.0) {
            return Status.INVALID_INPUT;
        }

        double targetDx = targetX - shooterX;
        double targetDy = targetY - shooterY;

        double maxVerticalLaunchSpeed = maxLaunchSpeed * SIN_LAUNCH_ANGLE;
        double discriminant = maxVerticalLaunchSpeed * maxVerticalLaunchSpeed
                - 2.0 * G * DELTA_HEIGHT;

        if (discriminant < 0.0) {
            return Status.NO_SOLUTION;
        }

        double sqrtDiscriminant = Math.sqrt(discriminant);
        double minFlightTime = (2.0 * DELTA_HEIGHT)
                / (maxVerticalLaunchSpeed + sqrtDiscriminant);
        double maxFlightTimeBySpeed = (maxVerticalLaunchSpeed + sqrtDiscriminant) / G;
        double maxFlightTime = Math.min(MAX_FLIGHT_TIME, maxFlightTimeBySpeed);

        if (!Double.isFinite(minFlightTime)
                || !Double.isFinite(maxFlightTime)
                || minFlightTime > maxFlightTime) {
            return Status.NO_SOLUTION;
        }

        double apexTime = Math.sqrt(2.0 * DELTA_HEIGHT / G);

        double ascendingUpper = Math.min(apexTime, maxFlightTime);
        double descendingLower = Math.max(apexTime, minFlightTime);

        if (mode == TrajectoryMode.ASCENDING || mode == TrajectoryMode.AUTO) {
            if (minFlightTime <= ascendingUpper
                    && searchInterval(
                    targetDx, targetDy, robotVx, robotVy,
                    minFlightTime, ascendingUpper,
                    minEntryAngleRad, maxLaunchSpeed,
                    TrajectoryMode.ASCENDING, out)) {
                return Status.OK;
            }
        }

        if (mode == TrajectoryMode.DESCENDING || mode == TrajectoryMode.AUTO) {
            if (descendingLower <= maxFlightTime
                    && searchInterval(
                    targetDx, targetDy, robotVx, robotVy,
                    descendingLower, maxFlightTime,
                    minEntryAngleRad, maxLaunchSpeed,
                    TrajectoryMode.DESCENDING, out)) {
                return Status.OK;
            }
        }

        out.invalidate();
        return Status.NO_SOLUTION;
    }

    private static boolean searchInterval(double targetDx, double targetDy, double robotVx, double robotVy,
                                          double lowerTime, double upperTime, double minEntryAngleRad, double maxLaunchSpeed,
                                          TrajectoryMode requestedMode, Solution out) {

        if (upperTime < lowerTime) {
            return false;
        }

        double previousTime = lowerTime;
        double previousResidual = evaluateResidual(
                previousTime, targetDx, targetDy, robotVx, robotVy);
        double previousDerivative = evaluateDerivative(
                previousTime, targetDx, targetDy, robotVx, robotVy);

        if (!Double.isFinite(previousResidual)) {
            return false;
        }

        if (Math.abs(previousResidual) <= DISTANCE_TOLERANCE
                && acceptCandidate(
                previousTime, targetDx, targetDy, robotVx, robotVy,
                minEntryAngleRad, maxLaunchSpeed, requestedMode, out)) {
            return true;
        }

        if (upperTime == lowerTime) {
            return false;
        }

        for (int i = 1; i <= SEARCH_STEPS; i++) {
            double currentTime = lowerTime
                    + (upperTime - lowerTime) * ((double) i / SEARCH_STEPS);
            double currentResidual = evaluateResidual(
                    currentTime, targetDx, targetDy, robotVx, robotVy);

            if (!Double.isFinite(currentResidual)) {
                previousTime = currentTime;
                previousResidual = currentResidual;
                previousDerivative = Double.NaN;
                continue;
            }

            if (Math.abs(currentResidual) <= DISTANCE_TOLERANCE
                    && acceptCandidate(
                    currentTime, targetDx, targetDy, robotVx, robotVy,
                    minEntryAngleRad, maxLaunchSpeed, requestedMode, out)) {
                return true;
            }

            double currentDerivative = evaluateDerivative(
                    currentTime, targetDx, targetDy, robotVx, robotVy);
            if (Double.isFinite(previousDerivative)
                    && Double.isFinite(currentDerivative)
                    && hasOppositeSigns(previousDerivative, currentDerivative)) {
                double extremumTime = refineDerivativeZero(
                        previousTime, currentTime,
                        previousDerivative, currentDerivative,
                        targetDx, targetDy, robotVx, robotVy);
                if (Double.isFinite(extremumTime)) {
                    double extremumResidual = evaluateResidual(
                            extremumTime, targetDx, targetDy, robotVx, robotVy);
                    if (Math.abs(extremumResidual) <= DISTANCE_TOLERANCE
                            && acceptCandidate(
                            extremumTime, targetDx, targetDy, robotVx, robotVy,
                            minEntryAngleRad, maxLaunchSpeed, requestedMode, out)) {
                        return true;
                    }
                }
            }

            if (Double.isFinite(previousResidual)
                    && hasOppositeSigns(previousResidual, currentResidual)) {
                double rootTime = refineRoot(
                        previousTime, currentTime,
                        previousResidual, currentResidual,
                        targetDx, targetDy, robotVx, robotVy);

                if (Double.isFinite(rootTime)
                        && acceptCandidate(
                        rootTime, targetDx, targetDy, robotVx, robotVy,
                        minEntryAngleRad, maxLaunchSpeed, requestedMode, out)) {
                    return true;
                }
            }

            previousTime = currentTime;
            previousResidual = currentResidual;
            previousDerivative = currentDerivative;
        }

        return false;
    }

    private static double refineDerivativeZero(double lowTime, double highTime, double lowDerivative,
                                               double highDerivative, double targetDx, double targetDy, double robotVx, double robotVy) {

        if (!hasOppositeSigns(lowDerivative, highDerivative)) {
            return Double.NaN;
        }

        for (int i = 0; i < MAX_BISECTION_ITERATIONS; i++) {
            double middleTime = 0.5 * (lowTime + highTime);
            double middleDerivative = evaluateDerivative(
                    middleTime, targetDx, targetDy, robotVx, robotVy);

            if (!Double.isFinite(middleDerivative)) {
                return Double.NaN;
            }
            if (Math.abs(middleDerivative) <= 1e-10
                    || highTime - lowTime <= TIME_TOLERANCE) {
                return middleTime;
            }

            if (hasOppositeSigns(lowDerivative, middleDerivative)) {
                highTime = middleTime;
                highDerivative = middleDerivative;
            } else {
                lowTime = middleTime;
                lowDerivative = middleDerivative;
            }
        }

        return 0.5 * (lowTime + highTime);
    }

    private static double refineRoot(double lowTime, double highTime, double lowResidual, double highResidual,
                                     double targetDx, double targetDy, double robotVx, double robotVy) {

        if (Math.abs(lowResidual) <= DISTANCE_TOLERANCE) {
            return lowTime;
        }
        if (Math.abs(highResidual) <= DISTANCE_TOLERANCE) {
            return highTime;
        }
        if (!hasOppositeSigns(lowResidual, highResidual)) {
            return Double.NaN;
        }

        for (int i = 0; i < MAX_BISECTION_ITERATIONS; i++) {
            double middleTime = 0.5 * (lowTime + highTime);
            double middleResidual = evaluateResidual(
                    middleTime, targetDx, targetDy, robotVx, robotVy);

            if (!Double.isFinite(middleResidual)) {
                return Double.NaN;
            }

            if (Math.abs(middleResidual) <= DISTANCE_TOLERANCE
                    || highTime - lowTime <= TIME_TOLERANCE) {
                return middleTime;
            }

            if (hasOppositeSigns(lowResidual, middleResidual)) {
                highTime = middleTime;
                highResidual = middleResidual;
            } else {
                lowTime = middleTime;
                lowResidual = middleResidual;
            }
        }

        return 0.5 * (lowTime + highTime);
    }

    private static boolean acceptCandidate(double flightTime, double targetDx, double targetDy, double robotVx,
                                           double robotVy, double minEntryAngleRad, double maxLaunchSpeed, TrajectoryMode requestedMode,
                                           Solution out) {

        if (!(flightTime > 0.0) || !Double.isFinite(flightTime)) {
            return false;
        }

        computeSolution(flightTime, targetDx, targetDy, robotVx, robotVy, out);

        if (!Double.isFinite(out.requiredLaunchSpeed)
                || out.requiredLaunchSpeed > maxLaunchSpeed + 1e-8
                || out.residual > DISTANCE_TOLERANCE * 10.0) {
            out.invalidate();
            return false;
        }

        if (requestedMode == TrajectoryMode.ASCENDING) {
            if (out.trajectoryType != TrajectoryType.ASCENDING
                    && out.trajectoryType != TrajectoryType.APEX) {
                out.invalidate();
                return false;
            }
        } else if (requestedMode == TrajectoryMode.DESCENDING) {
            if (out.trajectoryType == TrajectoryType.ASCENDING) {
                out.invalidate();
                return false;
            }
            double downwardEntryAngle = -out.entryAngleRadians;
            if (downwardEntryAngle + 1e-9 < minEntryAngleRad) {
                out.invalidate();
                return false;
            }
        }

        return true;
    }

    private static void computeSolution(double flightTime, double targetDx, double targetDy, double robotVx,
                                        double robotVy, Solution out) {

        double compensatedX = targetDx - robotVx * flightTime;
        double compensatedY = targetDy - robotVy * flightTime;
        double interceptDistance = Math.hypot(compensatedX, compensatedY);

        double heightTerm = DELTA_HEIGHT + 0.5 * G * flightTime * flightTime;
        double launchSpeed = heightTerm / (flightTime * SIN_LAUNCH_ANGLE);
        double verticalVelocity = DELTA_HEIGHT / flightTime - 0.5 * G * flightTime;
        double launchHorizontalSpeed = launchSpeed * COS_LAUNCH_ANGLE;

        double directionX = compensatedX / Math.max(interceptDistance, MIN_DISTANCE_EPSILON);
        double directionY = compensatedY / Math.max(interceptDistance, MIN_DISTANCE_EPSILON);

        double worldHorizontalVx = robotVx + launchHorizontalSpeed * directionX;
        double worldHorizontalVy = robotVy + launchHorizontalSpeed * directionY;
        double worldHorizontalSpeed = Math.hypot(worldHorizontalVx, worldHorizontalVy);

        double requiredHorizontalDistance = heightTerm * COT_LAUNCH_ANGLE;

        out.flightTime = flightTime;
        out.requiredLaunchSpeed = launchSpeed;
        out.aimAngleRadians = Math.atan2(compensatedY, compensatedX);
        out.aimAngleDegrees = (Math.toDegrees(out.aimAngleRadians) + 360) % 360;
        out.interceptDistance = interceptDistance;
        out.verticalVelocityAtTarget = verticalVelocity;
        out.horizontalVelocityAtTarget = worldHorizontalSpeed;
        out.entryAngleRadians = Math.atan2(verticalVelocity, worldHorizontalSpeed);
        out.entryAngleDegrees = Math.toDegrees(out.entryAngleRadians);
        out.residual = Math.abs(interceptDistance - requiredHorizontalDistance);

        if (verticalVelocity > VERTICAL_VELOCITY_EPSILON) {
            out.trajectoryType = TrajectoryType.ASCENDING;
        } else if (verticalVelocity < -VERTICAL_VELOCITY_EPSILON) {
            out.trajectoryType = TrajectoryType.DESCENDING;
        } else {
            out.trajectoryType = TrajectoryType.APEX;
        }
    }

    private static double evaluateResidual(double flightTime, double targetDx, double targetDy, double robotVx,
                                           double robotVy) {

        double compensatedX = targetDx - robotVx * flightTime;
        double compensatedY = targetDy - robotVy * flightTime;
        double distance = Math.hypot(compensatedX, compensatedY);
        double requiredDistance = (DELTA_HEIGHT
                + 0.5 * G * flightTime * flightTime) * COT_LAUNCH_ANGLE;

        return distance - requiredDistance;
    }

    private static double evaluateDerivative(double flightTime, double targetDx, double targetDy, double robotVx,
                                             double robotVy) {

        double compensatedX = targetDx - robotVx * flightTime;
        double compensatedY = targetDy - robotVy * flightTime;
        double distance = Math.hypot(compensatedX, compensatedY);

        if (distance <= MIN_DISTANCE_EPSILON) {
            return Double.NaN;
        }

        return -(compensatedX * robotVx + compensatedY * robotVy) / distance
                - G * flightTime * COT_LAUNCH_ANGLE;
    }

    private static boolean hasOppositeSigns(double a, double b) {
        return (a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0);
    }

}
