// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.StateMachine;
import edu.wpi.first.wpilibj.Timer;

public class StopIntakeCMD extends Command 
{
  
  public Timer timer;
  public Intake intake;
  public IntakeArm intakeArm;
  public Shooter shooter;
  public Boolean endBoolean;
  public StateMachine stateMachine;

  public StopIntakeCMD(Intake intake, IntakeArm intakeArm, Shooter shooter, StateMachine stateMachine) {
    this.intake = intake;
    this.intakeArm = intakeArm;
    this.stateMachine = stateMachine;
    this.shooter = shooter;
    addRequirements(intake, intakeArm);
  }

  @Override
  public void initialize() 
  {
     intake.StopIntake();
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
     return true;
  }

}
