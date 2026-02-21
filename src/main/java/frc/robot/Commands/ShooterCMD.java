// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.shooterConstants;

public class ShooterCMD extends Command 
{

  public Timer timer;
  Shooter shooter;
  Agitator agitator;
  private StateMachine stateMachine;
  private double speed;
  public ShooterCMD(Shooter shooter, Agitator agitator, StateMachine stateMachine, double speed) {
    this.stateMachine = stateMachine;
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;

    addRequirements(shooter, agitator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
   
    //shooter.runShooter(speed);
    shooter.runIndexer(shooterConstants.IndexerSpeedTop);

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
     
    //if(shooter.shooterAtSpeed()){
      //shooter.RunIndexer(shooterConstants.IndexerSpeedTop);
      //agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
      //agitator.RunAgitator(10);
      shooter.runIndexer(shooterConstants.IndexerSpeedTop);
    //}
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
    System.out.println("ShooterCMD ended, interrupted: " + interrupted);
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

