// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.Climb;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Shooter;

public class StopEverything extends Command 
{
  
  private final  Intake intake;
  private final  IntakeArm intakeArm;
  private final  Agitator agitator;
  private final  Climb climb;
  private final  CommandSwerveDrivetrain drivetrain;
  private final  Shooter shooter;

  public StopEverything(Intake intake, IntakeArm intakeArm, Agitator agitator, Climb climb, CommandSwerveDrivetrain drivetrain, Shooter shooter) {
    this.intake = intake;
    this.intakeArm = intakeArm;
    this.agitator = agitator;
    this.climb = climb;
    this.drivetrain = drivetrain;
    this.shooter = shooter;
    addRequirements(intake, intakeArm, agitator, climb, drivetrain, shooter);
  }

  @Override
  public void initialize() 
  {
   intake.StopIntake();
   intakeArm.stop();
   agitator.StopAgitator();
   climb.stop();
   shooter.stopIndexer();
   shooter.stopShooter();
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
