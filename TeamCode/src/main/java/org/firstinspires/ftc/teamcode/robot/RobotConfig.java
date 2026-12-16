package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConfig {

    public static double intakePower = 1;
    public static double limitAmps = 3.4;

    public static double targetRPM = 250;
    public static double shooterkS = 0.1756102778;
    public static double shooterkV = 0.0003752448739;
    public static double shooterkP = 0.0835;
    public static double ALVO_TPS = 960;
    public static double shooterREADY_TOL = 50;


    public static double turretkP = 0.04521222;
    public static double turretkI = 0.0;
    public static double turretkD = 0.003921222;
    public static double turretkS = 0.25;
    public static double turretkV = 0.1;
    public static double turretAlpha = 0.3;
    public static double turretLimitSpin = 130;
    public static double turretMaxIntegral = 50;
    public static double turretOFFSET_Y = -0.000;
    public static double turretOFFSET_X = 0.000;
    public static double turretMaxPower = 1;
    public static double turretLIMIT_BUFFER = 20;
    public static double turretTOLERANCE = 1;
    public static double turretMANUAL_POWER = .75;
    public static double turretCORRECTION_RATIO = 1;
    public static double turretGearRatio = 56.0 / 11.0;
    public static double turretTicksPerRev = 28.0 * (84.0 / 29.0) * turretGearRatio; // HD Hex = 28 ticks/volta; redução "4:1" é na real 76/21 (~3.62:1)
    public static double turretTicksPerDegree = turretTicksPerRev / 360.0;
}
