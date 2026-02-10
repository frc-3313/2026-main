// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

//import com.pathplanner.lib.util.PIDConstants;
 
  public final class shooterConstants
  {
      //SHOOTER
      public static final int ShooterLeft = 31;
      public static final int ShooterRight = 32;
      public static final int IndexerBotom = 33;
      public static final int IndexerTop = 34;
      

      //PID & Motion Magic Constants
      public static final double ShooterkP = 4.8;
      public static final double ShooterkI = 0.00001;
      public static final double ShooterkD = 0.1;

      public static final double ShooterCRUISE_VELOCITY = 8000;  // Units per 100ms
      public static final double ShooterACCELERATION = 200;     // Units per 100ms²
      public static final double ShooterJerk = 400;

            //PID & Motion Magic Constants
      public static final double IndexerTopkP = 4.8;
      public static final double IndexerTopkI = 0.00001;
      public static final double IndexerTopkD = 0.1;

      public static final double IndexerTopCRUISE_VELOCITY = 40;  // Units per 100ms
      public static final double IndexerTopACCELERATION = 40;     // Units per 100ms²
      public static final double IndexerTopJerk = 20;

                  //PID & Motion Magic Constants
      public static final double IndexerBottomkP = 4.8;
      public static final double IndexerBottomkI = 0.00001;
      public static final double IndexerBottomkD = 0.1;

      public static final double IndexerBottomCRUISE_VELOCITY = 40;  // Units per 100ms
      public static final double IndexerBottomACCELERATION = 40;     // Units per 100ms²
      public static final double IndexerBottomJerk = 20;
    // public static final double ShooterShooterSpeed = -8000;
    //   public static final double ShooterShooterSpeedLow = 1000;
      public static final double IndexerSpeedTop = 40;
      public static final double IndexerSpeedBottom = 40;

  }
 