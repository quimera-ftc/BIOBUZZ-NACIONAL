package org.firstinspires.ftc.teamcode.math;

import com.pedropathing.math.Pose;

public final class QSOTMController {
    private QSOTMController() {
    }

    private static final double G = 386.09;
    private static final double LAUNCH_ANGLE_RAD = Math.toRadians(56.4); // ang shooter
    private static final double SIN_LAUNCH_ANGLE = Math.sin(LAUNCH_ANGLE_RAD);
    private static final double COS_LAUNCH_ANGLE = Math.cos(LAUNCH_ANGLE_RAD);
    private static final double TAN_LAUNCH_ANGLE = SIN_LAUNCH_ANGLE / COS_LAUNCH_ANGLE;
    private static final double COT_LAUNCH_ANGLE = COS_LAUNCH_ANGLE / SIN_LAUNCH_ANGLE;
    private static final double EXIT_HEIGHT = 26.8 / 2.54; // altura shooter
    private static final double TARGET_HEIGHT = 155.0 / 2.54; // altura celula
    private static final double DELTA_HEIGHT = TARGET_HEIGHT - EXIT_HEIGHT;
    private static final double WHEEL_RADIUS = 3.7 / 2.54; // raio flywheel
    private static final double MAX_FLIGHT_TIME = 3.0;
    private static final double TIME_TOLERANCE = 1e-6;
    private static final double DISTANCE_TOLERANCE = 1e-5;
    private static final double MIN_DISTANCE = 1e-12;
    private static final int MAX_SOLVER_ITERATIONS = 40;

    public enum Status {
        OK,
        TARGET_TOO_CLOSE,
        TARGET_TOO_FAR,
        INVALID_INPUT,
        OUTSIDE_MONOTONIC_DOMAIN,
        NUMERICAL_FAILURE
    }

    public static final class Solution {

        public double flightTime;
        public double requiredLaunchSpeed;
        public double aimAngleRadians;
        public double aimAngleDegrees;
        public double interceptDistance;
        public double verticalVelocityAtTarget;
        public double residual;

        public double requiredMotorRpm(double transferFactor) {

            if (!Double.isFinite(transferFactor)
                    || transferFactor <= 0.0) {
                return Double.NaN;
            }
            double wheelSpeedPerRpm = 2.0 * Math.PI * WHEEL_RADIUS / 60.0;
            return requiredLaunchSpeed
                    / (transferFactor * wheelSpeedPerRpm);
        }
    }

    private static double computeMinFlightTime(double minEntryAngleRad) {

        double q = Math.tan(minEntryAngleRad)
                * TAN_LAUNCH_ANGLE;

        if (q < 0.0 || q >= 1.0) {
            return Double.POSITIVE_INFINITY;
        }

        double scaledHeight = DELTA_HEIGHT
                * (1.0 + q) / (1.0 - q);

        return Math.sqrt(2.0 * scaledHeight / G);
    }

    private static void computeSolution(
            double flightTime,
            double targetDx,
            double targetDy,
            double robotVx,
            double robotVy,
            Solution out) {

        double compensatedX = targetDx - robotVx * flightTime;

        double compensatedY = targetDy - robotVy * flightTime;

        double interceptDistance = Math.sqrt(compensatedX * compensatedX + compensatedY * compensatedY);

        double heightReached = DELTA_HEIGHT
                + 0.5 * G * flightTime * flightTime;

        double launchSpeed = heightReached
                / (flightTime * SIN_LAUNCH_ANGLE);

        double verticalVelocity = launchSpeed * SIN_LAUNCH_ANGLE
                - G * flightTime;

        double horizontalDistance = launchSpeed
                * COS_LAUNCH_ANGLE
                * flightTime;

        out.flightTime = flightTime;
        out.requiredLaunchSpeed = launchSpeed;
        out.aimAngleRadians = -Math.atan2(compensatedY, compensatedX);
        out.aimAngleDegrees = -Math.toDegrees(out.aimAngleRadians);
        out.interceptDistance = interceptDistance;
        out.verticalVelocityAtTarget = verticalVelocity;
        out.residual = Math.abs(interceptDistance - horizontalDistance);
    }

    public static Status solve(
            Pose shooterPos,
            Pose cellPos,
            double robotVx,
            double robotVy,
            Solution out
    ) {
        double minEntryAngleRad = 0;

        if (out == null
                || !Double.isFinite(shooterPos.x())
                || !Double.isFinite(shooterPos.y())
                || !Double.isFinite(cellPos.x())
                || !Double.isFinite(cellPos.y())
                || !Double.isFinite(robotVx)
                || !Double.isFinite(robotVy)
                || !Double.isFinite(minEntryAngleRad)) {
            return Status.INVALID_INPUT;
        }

        if (minEntryAngleRad >= Math.PI / 2.0 - LAUNCH_ANGLE_RAD) {
            return Status.INVALID_INPUT;
        }

        double targetDx = cellPos.x() - shooterPos.x();
        double targetDy = cellPos.y() - shooterPos.x();

        double shortestFlightTime = computeMinFlightTime(minEntryAngleRad);

        if (!Double.isFinite(shortestFlightTime)
                || shortestFlightTime >= MAX_FLIGHT_TIME) {

            return Status.INVALID_INPUT;
        }

        double robotSpeed = Math.sqrt(robotVx * robotVx + robotVy * robotVy);

        double maxMonotonicSpeed = G * shortestFlightTime * COT_LAUNCH_ANGLE;

        if (robotSpeed >= maxMonotonicSpeed) {
            return Status.OUTSIDE_MONOTONIC_DOMAIN;
        }

        double lowTime = shortestFlightTime;
        double highTime = MAX_FLIGHT_TIME;

        double lowX = targetDx - robotVx * lowTime;
        double lowY = targetDy - robotVy * lowTime;

        double lowDistance = Math.sqrt(lowX * lowX + lowY * lowY);

        double lowRequiredDistance = (DELTA_HEIGHT
                + 0.5 * G * lowTime * lowTime)
                * COT_LAUNCH_ANGLE;

        double lowResidual = lowDistance - lowRequiredDistance;

        if (lowResidual < 0.0) {
            return Status.TARGET_TOO_CLOSE;
        }

        if (lowResidual == 0.0) {

            computeSolution(
                    lowTime,
                    targetDx,
                    targetDy,
                    robotVx,
                    robotVy,
                    out);

            return Status.OK;
        }

        double highX = targetDx - robotVx * highTime;
        double highY = targetDy - robotVy * highTime;

        double highDistance = Math.sqrt(highX * highX + highY * highY);

        double highRequiredDistance = (DELTA_HEIGHT
                + 0.5 * G * highTime * highTime)
                * COT_LAUNCH_ANGLE;

        double highResidual = highDistance - highRequiredDistance;

        if (highResidual > 0.0) {
            return Status.TARGET_TOO_FAR;
        }

        if (highResidual == 0.0) {

            computeSolution(
                    highTime,
                    targetDx,
                    targetDy,
                    robotVx,
                    robotVy,
                    out);

            return Status.OK;
        }

        double flightTime = 0.5 * (lowTime + highTime);

        boolean converged = false;

        for (int i = 0; i < MAX_SOLVER_ITERATIONS; i++) {

            double compensatedX = targetDx - robotVx * flightTime;

            double compensatedY = targetDy - robotVy * flightTime;

            double distance = Math.sqrt(compensatedX * compensatedX + compensatedY * compensatedY);

            double requiredDistance = (DELTA_HEIGHT
                    + 0.5 * G * flightTime * flightTime)
                    * COT_LAUNCH_ANGLE;

            double residual = distance - requiredDistance;

            if (Math.abs(residual) <= DISTANCE_TOLERANCE) {
                converged = true;
                break;
            }

            if (residual > 0.0) {
                lowTime = flightTime;
            } else {
                highTime = flightTime;
            }

            double interval = highTime - lowTime;

            if (interval <= TIME_TOLERANCE) {

                flightTime = 0.5 * (lowTime + highTime);

                converged = true;
                break;
            }

            double newtonTime = Double.NaN;

            if (distance > MIN_DISTANCE) {

                double derivative = -(compensatedX * robotVx
                        + compensatedY * robotVy) / distance
                        - G * flightTime * COT_LAUNCH_ANGLE;

                if (derivative < 0.0) {

                    newtonTime = flightTime - residual / derivative;
                }
            }

            double margin = 0.05 * interval;

            if (Double.isFinite(newtonTime)
                    && newtonTime > lowTime + margin
                    && newtonTime < highTime - margin) {

                flightTime = newtonTime;

            } else {

                flightTime = 0.5 * (lowTime + highTime);
            }
        }

        if (!converged) {
            return Status.NUMERICAL_FAILURE;
        }

        computeSolution(
                flightTime,
                targetDx,
                targetDy,
                robotVx,
                robotVy,
                out);

        return Status.OK;
    }

}
