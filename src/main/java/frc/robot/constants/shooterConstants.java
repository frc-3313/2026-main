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
    public static final double ShooterkP = .7;
    public static final double ShooterkI = 0.0000;
    public static final double ShooterkD = 0.0000;
    public static final double ShooterkV = .113;
    public static final double SHOOTER_JERK = 0;
    public static final double ShooterACCELERATION = 800;

    public static final double ShooterCRUISE_VELOCITY = -4000;  // RPM as shooter converts to RPS
   // public static final double ShooterCRUISE_VELOCITY = -5000;  // RPM as shooter converts to RPS

    public static final double PassSpeed = -3000;

    // Indexer PID & Motion Magic
    private static final double INDEXER_kP           = .001;
    private static final double INDEXER_kI           = 0.00001;
    private static final double INDEXER_kD           = 0.1;
    private static final double INDEXER_kV           = 0.12;   // 1 / free speed RPS
    private static final double INDEXER_ACCELERATION = 200.0;  // RPS/s
    private static final double INDEXER_JERK         = 2000.0; // RPS/s² (0 = disabled)
    public static final double indexer_back_no_pid = -.1;
    public static final double indexer_forward_no_pid = .3;

    //public static final double ShooterShooterSpeed = -8000;
    //   public static final double ShooterShooterSpeedLow = 1000;
    public static final double IndexerSpeedTop = 1000;
}
 