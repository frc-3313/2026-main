// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class driverResetPoseCMD extends Command {
 
  private final  CommandSwerveDrivetrain swerveSubsystem;
  /** Creates a new AmpScoreCMD. */
  public driverResetPoseCMD(CommandSwerveDrivetrain m_SwerveSubsystem){
    // Use addRequirements() here to declare subsystem dependencies.
    swerveSubsystem = m_SwerveSubsystem;
    
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() 
  {
  // tilter.GoToPosition(Constants.Tilter.ampPosition); 
  // shooter.StartShooter();
   swerveSubsystem.driverResetPose();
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

    
  // shooter.StopAllMotors(); 
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
   
      return true;
  }
}
