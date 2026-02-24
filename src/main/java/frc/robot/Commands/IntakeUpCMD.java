// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.StateMachine;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.intakeArmConstants;

public class IntakeUpCMD extends Command 
{
  
  public Timer timer;
  public IntakeArm intakeArm;
  public Intake intake;
  public Boolean endBoolean;
  public StateMachine stateMachine;

  public IntakeUpCMD(IntakeArm intakeArm, Intake intake, StateMachine stateMachine) {
    this.intakeArm = intakeArm;
    this.intake = intake;
    this.stateMachine = stateMachine;
    addRequirements(intakeArm, intake);
  }

  @Override
  public void initialize() 
  {
   intakeArm.setHeight(intakeArmConstants.heightMIN);
   intake.StopIntake();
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
