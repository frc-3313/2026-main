// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

//import com.pathplanner.lib.util.PIDConstants;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;
 
  public final class climbConstants
  {
      //CLIMB
      public static final int ClimbMotor1 = 23;
      public static final int ClimbMotor2 = 24;
      public static final int Indexer = 25;

      //PID & Motion Magic Constants
      public static final double kP = 4.8;
      public static final double kI = 0.00001;
      public static final double kD = 0.1;

      public static final double CRUISE_VELOCITY = 2000;  // Units per 100ms
      public static final double ACCELERATION = 480;     // Units per 100ms²

      public static final double blueReefX = 4.797; //meters
      public static final double blueReefY = 4.386; //meters
      public static final double scoreRadius = 1.6256; //meters
      public static final double angleoffset = 5; //degrees

      //Soft Limits
      public static final double MIN_HEIGHT = 0.0;
      public static final double MAX_HEIGHT = 30000.0;

  }
 