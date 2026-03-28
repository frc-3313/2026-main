// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.Vector;


//import com.pathplanner.lib.util.PIDConstants;

import edu.wpi.first.math.util.Units;

public final class Constants
{

  public static final CANBus CANIVORE = new CANBus("canivore1");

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
  
  public static final class CandleConstants
  {
    public static final int candleId = 50;
    public static final RGBWColor black = new RGBWColor(0, 0, 0);
    public static final RGBWColor yellow = new RGBWColor(242, 60, 0);
    public static final RGBWColor purple = new RGBWColor(184, 0, 185);
    public static final RGBWColor white = new RGBWColor(255, 230, 220);
    public static final RGBWColor green = new RGBWColor(56, 209, 0);
    public static final RGBWColor blue = new RGBWColor(0, 74, 179);
    public static final RGBWColor red = new RGBWColor(255, 0, 0);
    public static final RGBWColor orange = new RGBWColor(227, 110, 7);
        // LEDs 0–7  : CANdle onboard LEDs
    // LEDs 8–37 : External strip (30 LEDs)
    public static final int ONBOARD_START = 0;
    public static final int ONBOARD_END   = 7; // inclusive
    public static final int STRIP_START = 8;
    public static final int STRIP_END   = 67; // inclusive
  }
  public static final class VisionConstants {

    public static final String LIMELIGHT_NAME = "limelight-swerve";


    public static final Transform3d ROBOT_TO_CAMERA = new Transform3d(new Translation3d(.18415, .320675, 0.1666875), new Rotation3d(Math.toRadians(180), Math.toRadians(28.44), 0));

    public static final Vector<N3> SINGLE_TAG_STD_DEVS = VecBuilder.fill(1.0, 1.0, 2.0);
    public static final Vector<N3> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1.0); 


    public static final int TARGET_TAG_ID = 4;
    public static final double FOLLOW_DISTANCE_METERS = 1.5;
    public static final double FOLLOW_SPEED = 0.5;

    public static final double FOLLOW_KP_TRANSLATION = 0.2;
    public static final double FOLLOW_KP_ROTATION = 0.02;

    public static final double DISTANCE_TOLERANCE = 0.1;
    public static final double ANGLE_TOLERANCE = 2.0;
    public static final String LEFT = "limelight-left";
    public static final String RIGHT = "limelight-right";
  }
  
}