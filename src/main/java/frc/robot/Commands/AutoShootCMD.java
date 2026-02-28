// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;


import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.shooterConstants;

public class AutoShootCMD extends Command 
{

  public Timer timer;
  Shooter shooter;
  Agitator agitator;
  private StateMachine stateMachine;
  private double speed;
  public AutoShootCMD(Shooter shooter, Agitator agitator, StateMachine stateMachine, double speed) {
    this.stateMachine = stateMachine;
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;
    this.timer = new Timer();

    addRequirements(shooter, agitator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
   
    shooter.runShooter(speed);
    timer.start();
    //shooter.runIndexer(shooterConstants.IndexerSpeedTop);

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
     
  if(shooter.shooterAtSpeed()){
      agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
      shooter.runIndexer(shooterConstants.IndexerSpeedTop);
    }
  if(!shooter.Sensor()){
    timer.reset();
    timer.start();
  }
    SmartDashboard.putNumber("timer", timer.get());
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
    if(timer.hasElapsed(1)){
      return true;
    }
    return false;
  }

}

