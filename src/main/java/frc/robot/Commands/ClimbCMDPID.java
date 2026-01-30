// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Climb;
import frc.robot.subsystems.IntakeArm;
import frc.robot.constants.intakeArmConstants;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.climbConstants;

public class ClimbCMDPID extends Command 
{

  public Timer timer;
  Climb climber;
  IntakeArm intake;
  double targetPosition;
  private final PIDController pidController;
  private double kp = .1;
  private double kd = .00;

  boolean climberHasStarted;
  private StateMachine stateMachine;
  public ClimbCMDPID(Climb climber, IntakeArm intake, StateMachine stateMachine, double targetPosition) {
    this.stateMachine = stateMachine;
    this.intake = intake;
    this.climber = climber;
    this.targetPosition = targetPosition;
    this.pidController = new PIDController(kp, 0.0, kd);

    addRequirements(climber, intake);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
    timer = new Timer();
    timer.start();
    climberHasStarted = false;


   
       if(intake.getEncoder().getPosition() == intakeArmConstants.heightMAX)
      {
        climber.setHeight(targetPosition);
        climberHasStarted = true;
       }
    
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
    
      
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
    
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return true;
  }
}
