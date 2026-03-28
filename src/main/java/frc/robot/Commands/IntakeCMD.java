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

public class IntakeCMD extends Command 
{
  
  private final  Intake intake;
  private final  IntakeArm intakeArm;
  private final  Shooter shooter;

  public IntakeCMD(Intake intake, IntakeArm intakeArm, Shooter shooter) {
    this.intake = intake;
    this.intakeArm = intakeArm;
    this.shooter = shooter;
    addRequirements(intake, intakeArm);
  }

  @Override
  public void initialize() 
  {
   intakeArm.setHeight(intakeArmConstants.heightMAX);
  }

  @Override
  public void execute()
  {
    if(intakeArm.atSetpointDown())
    {
      intake.RunIntake(.6);
      shooter.runIndexer(shooterConstants.indexer_back_no_pid);
    }
  }
  

  @Override
  public void end(boolean interrupted) 
  {
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if(intakeArm.atSetpointDown())
    {
     return true;
    } 
    else
    {
     return false;
    }
  }

}
