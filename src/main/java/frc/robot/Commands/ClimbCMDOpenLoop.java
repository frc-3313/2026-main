// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Climb;
import frc.robot.subsystems.StateMachine;

public class ClimbCMDOpenLoop extends Command 
{
  Climb climber;
  CommandXboxController opCrontroller;

  boolean climberHasStarted;
  private StateMachine stateMachine;
  public ClimbCMDOpenLoop(Climb climber, StateMachine stateMachine, CommandXboxController opController) {
    this.stateMachine = stateMachine;
    this.climber = climber;
    this.opCrontroller = opController;

    addRequirements(climber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
        climber.setLeftHeight(climber.getCurrentLeftPosition()+(10*opCrontroller.getLeftY()));
        climber.setRightHeight(climber.getCurrentRightPosition()+(10*opCrontroller.getRightY()));
        climberHasStarted = true;
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
    // if(climber.LeftAtBottom().getAsBoolean())
    // {
    //     climber.setLeftSpeed(0);  
    // }
    // else
    // {
        if(opCrontroller.getRightY() > .5 || opCrontroller.getRightY()< -.5)
        climber.setRightHeight(climber.getCurrentRightPosition()+(10*opCrontroller.getRightY()));
    // }
     //if(climber.RightAtBottom().getAsBoolean())
    // {
    //     climber.setRightSpeed(0);  
    // }
    // else
    // {
    if(opCrontroller.getLeftY() > .5 || opCrontroller.getLeftY()< -.5)
        climber.setLeftHeight(climber.getCurrentLeftPosition()+(10*opCrontroller.getLeftY()));
    // }
}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
            climber.stop();

  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return false;
  }
}
