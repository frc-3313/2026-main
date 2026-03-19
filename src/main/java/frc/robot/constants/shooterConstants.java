// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

public final class shooterConstants {
    //SHOOTER
    public static final int ShooterLeft = 31;
    public static final int ShooterRight = 32;
    //public static final int IndexerBotom = 33;
    public static final int IndexerTop = 34;

    //PID & Motion Magic Constants
    public static final double ShooterkP = .00001;
    public static final double ShooterkI = 0.0000;
    public static final double ShooterkD = 0.0001;
    public static final double ShooterkV = .113;
    public static final double SHOOTER_JERK = 0;
    public static final double ShooterACCELERATION = 400;

   // public static final double ShooterCRUISE_VELOCITY = -6380;  // RPM as shooter converts to RPS
    public static final double ShooterCRUISE_VELOCITY = -5000;  // RPM as shooter converts to RPS

    public static final double PassSpeed = -3000;

    //PID & Motion Magic Constants
    public static final double IndexerTopkP = 4.8;
    public static final double IndexerTopkI = 0.00001;
    public static final double IndexerTopkD = 0.1;

    public static final double IndexerTopCRUISE_VELOCITY = 1;  // Units per 100ms
    public static final double IndexerTopACCELERATION = 1;     // Units per 100ms²
    public static final double IndexerTopJerk = 1;

    //public static final double ShooterShooterSpeed = -8000;
    //   public static final double ShooterShooterSpeedLow = 1000;
    public static final double IndexerSpeedTop = .2;
}
 