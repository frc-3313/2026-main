// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.intakeArmConstants;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Shooter;

public class IntakeUpCMD extends Command 
{
  
  private final  IntakeArm intakeArm;
  private final  Intake intake;
  private final  Agitator agitator;
  private final  Shooter shooter;

  public IntakeUpCMD(IntakeArm intakeArm, Intake intake, Agitator agitator, Shooter shooter) {
    this.intakeArm = intakeArm;
    this.intake = intake;
    this.agitator = agitator;
    this.shooter = shooter;
    addRequirements(intakeArm, intake, agitator, shooter);
  }

  @Override
  public void initialize() 
  {
   intakeArm.setHeight(intakeArmConstants.heightMIN);
   intake.StopIntake();
   agitator.StopAgitator();
   shooter.stopIndexer();
  }

  @Override
  public void execute()
  {

  }
  

  @Override
  public void end(boolean interrupted) 
  {
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if((intakeArm.atSetpoint()))
    {
     return true;
    } 
    else
    {
     return false;
    }
  }

}
