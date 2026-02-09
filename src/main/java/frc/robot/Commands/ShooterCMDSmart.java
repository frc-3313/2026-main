// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;


import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.constants.AgitatorConstants;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.shooterConstants;

public class ShooterCMDSmart extends Command 
{

  public Timer timer;
  Shooter shooter;
  Agitator agitator;
  CommandXboxController controller;
  CommandSwerveDrivetrain drivetrain;
 double desAngle;
 double targetReefCenterX;
  double targetReefCenterY;
  boolean isRedAlliance;
  boolean climberHasStarted;
  static final double blueReefCenterX = 176.75 * 0.0254; //4.49 meters
  static final double blueReefCenterY = 158.5 * 0.0254; //4.03 meters
  static final double redReefCenterX = 13.05;
  static final double redReefCenterY = 4.03;
  private StateMachine stateMachine;
  private final SwerveRequest.FieldCentricFacingAngle snapDrive = new FieldCentricFacingAngle();
  private double speed;
  public ShooterCMDSmart(Shooter shooter, Agitator agitator, StateMachine stateMachine, double speed) {
    this.stateMachine = stateMachine;
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;

    addRequirements(shooter);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize()
  {
    snapDrive.HeadingController = new PhoenixPIDController(Constants.DrivebaseConstants.KPSteer, 0, 0);
    snapDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
    timer = new Timer();
    timer.start();
   
    shooter.RunShooter(speed);
    
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() 
  {
     Pose2d curPose = drivetrain.getState().Pose;
    desAngle = GetRotationAngle(curPose.getX(), curPose.getY());

    drivetrain.setControl(snapDrive.withTargetDirection(Rotation2d.fromDegrees(desAngle))
    .withVelocityX(-controller.getLeftY() * Math.abs(controller.getLeftY()) * stateMachine.getMaxSpeed()) // Drive forward with negative Y (forward)
    .withVelocityY(-controller.getLeftX()* Math.abs(controller.getLeftX()) * stateMachine.getMaxSpeed())); // Drive left with negative X (left)););
  }
  {
    if(shooter.ShooterAtSpeed(speed)){
      shooter.RunIndexer(shooterConstants.IndexerSpeedTop, shooterConstants.IndexerSpeedBottom);
      agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
    }
      
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted)
  {
    shooter.StopShooter();
    shooter.StopIndexer();
    //agitator.StopAgitator();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() 
  {
    return false;
  }
   private double GetRotationAngle(double x, double y)
  {
    double deltaX = x - targetReefCenterX;
    double deltaY = y - targetReefCenterY;

    double angle = Math.toDegrees(Math.atan2(deltaY, deltaX));
    if(isRedAlliance)
    {
      if(angle > 150 || angle < -150)
        return 180;
      else if(angle > -150 && angle <= -90)
        return -120;
      else if(angle > -90 && angle <= -30)
        return -60;
      else if(angle > -30 && angle <= 30)
        return 0.01;
      else if(angle > 30 && angle <= 90)
        return 60;
      else
        return 120;
      }
      else
    {
      if(angle > 150 || angle < -150)
        return 0;
      else if(angle > -150 && angle <= -90)
        return 60;
      else if(angle > -90 && angle <= -30)
        return 120;
      else if(angle > -30 && angle <= 30)
        return 180;
      else if(angle > 30 && angle <= 90)
        return -120;
      else
        return -60;
    }
  }

}

