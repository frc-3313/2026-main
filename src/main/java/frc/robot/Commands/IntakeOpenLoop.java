// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.IntakeArm;

public class IntakeOpenLoop extends Command 
{
  private final IntakeArm intakearm;
  private final CommandXboxController opCrontroller;

  public IntakeOpenLoop(IntakeArm intakearm, CommandXboxController opController) {
    this.intakearm = intakearm;
    this.opCrontroller = opController;

    addRequirements(intakearm);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
    if(Math.abs(opCrontroller.getRightY()) > .15) 
      intakearm.setHeight(intakearm.getCurrentPosition() + opCrontroller.getRightY()/10);

}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {


  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return false;
  }
}
