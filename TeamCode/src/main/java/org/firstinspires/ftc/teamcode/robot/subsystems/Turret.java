package org.firstinspires.ftc.teamcode.robot.subsystems;


import static org.firstinspires.ftc.teamcode.math.TurretController.clampToLimits;
import static org.firstinspires.ftc.teamcode.math.TurretController.normalizeDegrees;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretAlpha;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretLIMIT_BUFFER;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretLimitSpin;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMaxIntegral;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretMaxPower;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretTOLERANCE;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.turretTicksPerDegree;

import androidx.annotation.NonNull;


import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.math.QSOTMController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.math.TurretController;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.FieldPose;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;
import java.util.function.Supplier;

public class Turret{
    double manualPower = 0;
    public final DcMotorEx motor;
    private double lastError = 0, lastTime = 0, lastFilteredDerivative = 0;
    private double integral = 0;
    private double zeroTicks = 0;
    private final Alliance alliance;
    private Pose currentPose;
    private double currentVx = 0.0, currentVy = 0.0;
    private Mode mode = Mode.IDLE;
    private final QSOTMController.Solution qsotmSolution = new QSOTMController.Solution();
    int sas;
    Telemetry telemetry;
    HardwareMap hardwareMap;
    public enum Mode {
        IDLE,
        TRACKING,
        MANUAL,
    }
    public Turret(@NonNull HardwareMap hardwareMap, @NonNull Pose startPose, @NonNull Alliance alliance) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");

        currentPose = startPose;
        this.alliance = alliance;

        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        motor.setDirection(DcMotorEx.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    public Turret(@NonNull HardwareMap hardwareMap, @NonNull Pose startPose, @NonNull Alliance alliance, Telemetry telemetry) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");

        currentPose = startPose;
        this.alliance = alliance;

        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        motor.setDirection(DcMotorEx.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        this.telemetry = telemetry;

        sas = hardwareMap.appContext.getResources().getIdentifier(
                "faaah",
                "raw",
                hardwareMap.appContext.getPackageName()
        );
        this.hardwareMap = hardwareMap;
    }

    public void setManualPower(double power) {
        manualPower = power;
    }

    public void resetController() {
        integral = 0;
        lastError = 0;
    }

    public boolean aligned() {
        return Math.abs(getDistanceToTarget()) <= turretTOLERANCE;
    }

    public void update(Pose pose, double vx, double vy) {
        currentPose = pose;

        currentVx = vx;
        currentVy = vy;

        double currentTime = System.nanoTime() / 1e+9;
        double dt = (currentTime - lastTime);
        if (dt <= 0.002 || dt > 0.1) dt = 0.02;
        lastTime = currentTime;

        switch (mode) {

            case TRACKING:
                if (aligned()) {
                    setPower(0);
                } else {

                    double error = clampToLimits(getDistanceToTargetQSOTM());

                    integral += error * dt;
                    integral = Range.clip(integral, -turretMaxIntegral, turretMaxIntegral);
                    double derivative = (error - lastError) / dt;
                    double filteredDerivative = (turretAlpha * derivative) + ((1.0 - turretAlpha) * lastFilteredDerivative);

                    lastFilteredDerivative = filteredDerivative;
                    setPower(TurretController.calculatePower(integral, error, filteredDerivative));
                    lastError = error;
                }
                break;

            case MANUAL:
                double safePower = getSafePower();
                setPower(safePower);
                manualPower = 0;
                break;

            case IDLE:
            default:
                manualPower = 0;
                setPower(0);
                break;
        }
    }

    public double getDistanceLimits() {
        return turretLimitSpin - Math.abs(getRawAngle());
    }
    private double getSafePower() {
        double currentAngle = getRawAngle();
        double safePower = manualPower;

        if (manualPower > 0) {
            if (currentAngle % 360 >= turretLimitSpin) {
                safePower = 0;
            } else if (currentAngle % 360 > turretLimitSpin - turretLIMIT_BUFFER) {
                double distanceToLimit = turretLimitSpin - (currentAngle % 360);
                safePower = manualPower * (distanceToLimit / turretLIMIT_BUFFER);
            }
        }
        else if (manualPower < 0) {
            if (currentAngle % 360 <= -turretLimitSpin) {
                safePower = 0;
            } else if (currentAngle % 360 < -turretLimitSpin + turretLIMIT_BUFFER) {
                double distanceToLimit = (currentAngle % 360) - (-turretLimitSpin);
                safePower = manualPower * (distanceToLimit / turretLIMIT_BUFFER);
            }
        }
        return safePower;
    }

    public void setMode(Mode newMode) {
        if (this.mode != Mode.TRACKING && newMode == Mode.TRACKING) {
            resetController();
        }
        this.mode = newMode;
    }

    public Mode getMode() {
        return mode;
    }

    public double getDistanceToTarget() {
        double target = TurretController.computeTargetAngle(currentPose, getTrackingPose());
        return target - getRawAngle();
    }

    public double getDistanceToTargetQSOTM() {
        QSOTMController.Status status = QSOTMController.solve(TurretController.getTurretPose(currentPose), getTrackingPose(), currentVx, currentVy, qsotmSolution);
        double target = normalizeDegrees(-qsotmSolution.aimAngleDegrees);
        if (telemetry != null) {
            telemetry.addData("abs angle target", -(target - getRawAngle()));
            telemetry.addData("result qsotm", target);
        }
        if (status != QSOTMController.Status.OK) {
            SoundPlayer.getInstance().startPlaying(hardwareMap.appContext, sas);

        }
        return -(target - getRawAngle());
    }

    public Pose getTrackingPose() {

        if (alliance == Alliance.BLUE) {

            if (currentPose.y() >= 70.75) {
                return FieldPose.topNestBLUE;
            } else return FieldPose.bottomNestBLUE;

        } else {

            if (currentPose.y() >= 70.75) {
                return FieldPose.topNestRED;
            } else return FieldPose.bottomNestRED;
        }

    }

    public double getRawAngle() {
        return (motor.getCurrentPosition()) / turretTicksPerDegree;
    }

    public void correct(double deg) {
        zeroTicks += (deg * turretTicksPerDegree);
    }

    public double getZeroTicks() {
        return zeroTicks;
    }

    public void resetEncoder() {
        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void setPower(double power) {
        motor.setPower(Range.clip(power, -turretMaxPower, turretMaxPower));
    }

    public Command autoaim(Supplier<Pose> poseSupplier) {
        return Command.build()
                .setStart(() -> setMode(Mode.TRACKING))
                .setExecute(() -> {})
                .setEnd((endCondition) -> {
                    setMode(Mode.IDLE);
                    setPower(0);
                })
                .requiring(this);
    }



}