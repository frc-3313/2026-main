// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.intakeArmConstants;
import frc.robot.constants.shooterConstants;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Shooter;

public class IntakerReverseCMD extends Command 
{
  
  private final  Intake intake;

  public IntakerReverseCMD(Intake intake) {
    this.intake = intake;
    addRequirements(intake);
  }

  @Override
  public void initialize() 
  {
   intake.RunIntake(-.6);
  }

  @Override
  public void execute()
  {

  }
  

  @Override
  public void end(boolean interrupted) 
  {
    intake.StopIntake();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
     return false;
  }

}
