// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.Constants;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.intakeConstants;
import frc.robot.constants.intakeArmConstants;

public class IntakeCMD extends Command 
{
  
  public Timer timer;
  public Intake intake;
  public IntakeArm intakeArm;
  public Boolean endBoolean;
  public StateMachine stateMachine;

  public IntakeCMD(Intake intake, IntakeArm intakeArm, StateMachine stateMachine) {
    this.intake = intake;
    this.intakeArm = intakeArm;
    this.stateMachine = stateMachine;
    addRequirements(intake, intakeArm);
  }

  @Override
  public void initialize() 
  {
   intakeArm.setHeight(intakeArmConstants.heightMIN);
  }

  @Override
  public void execute()
  {
    
      if((intakeArm.atSetpoint()))
      {
        intake.RunIntake(-25);
      }
    }
  

  @Override
  public void end(boolean interrupted) 
  {
     intake.RunIntake(-25);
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
