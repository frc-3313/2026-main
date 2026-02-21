// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

//import com.pathplanner.lib.util.PIDConstants;
 
  public final class intakeArmConstants
  {
      //INTAKE
      public static final int IntakeArm = 38;
      public static final int CanCoder = 39;
      //PID & Motion Magic Constants
      public static final double kP = 150;
      public static final double kI = 0.00001;
      public static final double kD = 0.1;

      public static final double CRUISE_VELOCITY = 1;  // Units per 100ms
      public static final double ACCELERATION = 1;     // Units per 100ms²

      public static final double heightMIN = 0.34
      ; 
      public static final double heightMAX = 0.56598;
      //public static final double heightMAX = 0.46598; 
      //public static final double heightMIN = 0.418604;

  }
 