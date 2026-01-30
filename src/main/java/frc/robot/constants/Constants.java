// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

import com.ctre.phoenix6.signals.RGBWColor;

//import com.pathplanner.lib.util.PIDConstants;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.subsystems.CANdleSystem;

public final class Constants
{

  public static final String CANIVORE = "canivore1";

  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592; // 32lbs * kg per pound
  public static final double LOOP_TIME  = 0.13; //s, 20ms + 110ms sprk max velocity lag

  /*public static final class AutonConstants
  {
    public static final PIDConstants TRANSLATION_PID = new PIDConstants(5, 0, 0);
    public static final PIDConstants ANGLE_PID   = new PIDConstants(0.4, 0, 0.01);
  }*/

  public static final class DrivebaseConstants
  {

    // Hold time on motor brakes when disabled
    public static final double WHEEL_LOCK_TIME = 10; // seconds
    public static final double MAX_SPEED = Units.feetToMeters(14.5); //max 14.5
    public static final double KPDrive = 10;
    public static final double KPSteer = 7;
  }

  public static class OperatorConstants
  {

    // Joystick 
    public static final double LEFT_X_DEADBAND  = 0.1;
    public static final double LEFT_Y_DEADBAND  = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;
    public static final double TURN_CONSTANT    = 6;
  }
  
  public static final class Limelight
  {

    public static final String LEFT = "limelight-mech";//FIXME
    public static final String RIGHT = "limelight-right";

  }
  public static final class Candle
  {
    public static final RGBWColor black = new RGBWColor(0, 0, 0);
    public static final RGBWColor yellow = new RGBWColor(242, 60, 0);
    public static final RGBWColor purple = new RGBWColor(184, 0, 185);
    public static final RGBWColor white = new RGBWColor(255, 230, 220);
    public static final RGBWColor green = new RGBWColor(56, 209, 0);
    public static final RGBWColor blue = new RGBWColor(0, 74, 179);
    public static final RGBWColor red = new RGBWColor(255, 0, 0);
    public static final RGBWColor orange = new RGBWColor(227, 110, 7);
  }
  
}