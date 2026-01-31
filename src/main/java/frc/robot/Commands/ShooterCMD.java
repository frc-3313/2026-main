// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.climbConstants;
import frc.robot.constants.shooterConstants;

public class ShooterCMD extends Command 
{

  public Timer timer;
  Shooter shooter;
  Agitator agitator;
  double targetPosition;
  private final PIDController pidController;
  private double kp = .1;
  private double kd = .00;

  boolean climberHasStarted;
  private StateMachine stateMachine;
  public ShooterCMD(Shooter shooter, Agitator agitator, StateMachine stateMachine, double targetPosition) {
    this.stateMachine = stateMachine;
    this.agitator = agitator;
    this.shooter = shooter;
    this.targetPosition = targetPosition;
    this.pidController = new PIDController(kp, 0.0, kd);

    addRequirements(shooter, agitator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
    timer = new Timer();
    timer.start();
    climberHasStarted = false;


   
     shooter.RunShooter(shooterConstants.ShooterSpeed);
    
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
    if(shooter.ShooterAtSpeed(shooterConstants.ShooterSpeed)){
      shooter.RunIndexer(shooterConstants.IndexerSpeed);
      agitator.RunAgitator();//wait for agitator constants
    }
      
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
    shooter.StopShooter();
    shooter.StopIndexer();
    agitator.StopAgitator();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return false;
  }
}
