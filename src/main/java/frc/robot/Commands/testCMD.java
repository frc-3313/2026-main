// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.test;

public class testCMD extends Command 
{
  public test test1;
  
  double scoreSpeed;
  public boolean timerStarted;

  public testCMD(test m_test1, double scoreSpeed)
  {
    test1 = m_test1;
    this.scoreSpeed = scoreSpeed;
    addRequirements(test1); 
  }

  @Override
  public void initialize() 
  {

      test1.RunIntake(scoreSpeed);
  }

  @Override
  public void execute() 
  {
  }

  @Override
  public void end(boolean interrupted) 
  {
      test1.StopIntake();
      //SmartDashboard.putBoolean("intake is done", true);
  }

  @Override
  public boolean isFinished() {

    return false;
  }
  @Override
  public InterruptionBehavior getInterruptionBehavior()
  {
    return Command.InterruptionBehavior.kCancelSelf;
  }
}
