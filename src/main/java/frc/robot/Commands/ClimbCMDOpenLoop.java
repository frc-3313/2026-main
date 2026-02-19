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
        climber.setRightSpeed(opCrontroller.getRightY()*10);
        climber.setLeftSpeed(opCrontroller.getLeftY()*10);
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
        if(opCrontroller.getRightY() < .1 || opCrontroller.getRightY()< -.1)

      climber.setLeftSpeed(opCrontroller.getRightY()*10);  
    // }
     //if(climber.RightAtBottom().getAsBoolean())
    // {
    //     climber.setRightSpeed(0);  
    // }
    // else
    // {
    if(opCrontroller.getLeftY() < .1 || opCrontroller.getLeftY()< -.1)
      climber.setLeftSpeed(opCrontroller.getLeftY()*10);  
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
