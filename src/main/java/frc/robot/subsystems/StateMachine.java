
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.generated.TunerConstants;

public class StateMachine extends SubsystemBase 
{
  private double distanceToHub = 0;
  private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double kp = .005, ki, kd, kS, kG, kV, kA;

  //Score Height Methods
  public void setDistanceToHub(double input) { distanceToHub = input; }
  public double getDistanceToHub() { return distanceToHub; }
  public double getMaxSpeed() { return MaxSpeed; }

  public void periodic()
  {     
    
  }
}
