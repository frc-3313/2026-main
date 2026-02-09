// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

//import com.pathplanner.lib.util.PIDConstants;
  public final class climbConstants
  {
      //CLIMB
      public static final int ClimbMotorRight = 40;
      public static final int ClimbMotorLeft = 41;

      //PID & Motion Magic Constants
      public static final double RightkP = 4.8;
      public static final double RightkI = 0.00001;
      public static final double RightkD = 0.1;
      public static final double RightCRUISE_VELOCITY = 25;  // Units per 100ms
      public static final double RightACCELERATION = 25;     // Units per 100ms²
      public static final double RightclimbUp = 4.797; //TODO
      public static final double RightclimbDown = 4.386; //TODO

      
      public static final double LeftkP = 4.8;
      public static final double LeftkI = 0.00001;
      public static final double LeftkD = 0.1;
      public static final double LeftCRUISE_VELOCITY = 25;  // Units per 100ms
      public static final double LeftACCELERATION = 25;     // Units per 100ms²
      public static final double LeftclimbUp = 4.797; //TODO
      public static final double LeftclimbDown = 4.386; //TODO
      
      //Soft Limits
      public static final double RightMIN_HEIGHT = 0.0;
      public static final double RightMAX_HEIGHT = 30000.0;
      public static final double LeftMIN_HEIGHT = 0.0;
      public static final double LeftMAX_HEIGHT = 30000.0;


  }
 