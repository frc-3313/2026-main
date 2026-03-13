// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Auto;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Agitator;
import frc.robot.constants.shooterConstants;

public class AutoShootCMD extends Command 
{

  public Timer sensorTimer;
  public Timer AutoShootCMDTimer;
  Shooter shooter;
  Agitator agitator;
  private double speed;
  public AutoShootCMD(Shooter shooter, Agitator agitator, double speed) {
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;
    this.sensorTimer = new Timer();
    this.AutoShootCMDTimer = new Timer();

    addRequirements(shooter, agitator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
   
    shooter.runShooter(speed);
    sensorTimer.start();
    AutoShootCMDTimer.start();
    //shooter.runIndexer(shooterConstants.IndexerSpeedTop);

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
        

  if(Math.abs(shooter.getShooterSpeed()) > 5200){
      agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
      shooter.runIndexer(shooterConstants.IndexerSpeedTop);
    }
  if(!shooter.Sensor()){
    sensorTimer.reset();
    sensorTimer.start();
  }
    SmartDashboard.putNumber("Sensor timer", sensorTimer.get());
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
    if(AutoShootCMDTimer.hasElapsed(5))
    {
      if(sensorTimer.hasElapsed(1)){
        return true;
      }
      return false;
    }
    else
    {
      return false;
    }
  }
}

