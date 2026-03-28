// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.constants.shooterConstants;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.Shooter;

public class ShooterCMD extends Command 
{

  private final Shooter shooter;
  private final Agitator agitator;
  private double speed;
  public ShooterCMD(Shooter shooter, Agitator agitator, double speed) {
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;

    addRequirements(shooter, agitator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
   
    shooter.runShooter(speed);
    //shooter.runIndexer(shooterConstants.IndexerSpeedTop);

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
     
   if(Math.abs(shooter.getShooterRPM()) > Math.abs(shooterConstants.ShooterCRUISE_VELOCITY) ){
      agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
      shooter.runIndexer(shooterConstants.indexer_forward_no_pid);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
    shooter.stopShooter();
    shooter.stopIndexer();
    agitator.StopAgitator();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return false;
  }

}

