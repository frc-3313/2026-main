// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.Constants;

public class Limelight extends Command {

  CommandSwerveDrivetrain drivetrain;
  StateMachine stateMachine;
  Intake intake;
  CommandXboxController controller;
  double desAngle;
  private final SwerveRequest.FieldCentricFacingAngle snapDrive = new FieldCentricFacingAngle()
  .withDriveRequestType(com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType.OpenLoopVoltage);

  public Limelight(StateMachine stateMachine, Intake intake, CommandSwerveDrivetrain drivetrain, CommandXboxController controller) {
    this.stateMachine = stateMachine;
    this.intake = intake;
    this.drivetrain = drivetrain;
    this.controller = controller;
    addRequirements(intake, drivetrain);
    snapDrive.HeadingController = new PhoenixPIDController(Constants.DrivebaseConstants.KPSteer, 0, 0);
    snapDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void initialize() 
  {
    intake.RunIntake(-10);
  }

  @Override
  public void execute() 
  {
        intake.RunIntake(-10);

    Pose2d currentPos = drivetrain.getState().Pose;
    if(DriverStation.getAlliance().get() == DriverStation.Alliance.Red)
    {
      if(currentPos.getY() > 4.0259)
        desAngle = 60;
      else
        desAngle = -60;
    }
    else
    {    
      if(currentPos.getY() > 4.0259)
        desAngle = -54;
      else
        desAngle = 54;
    }

  
    
    drivetrain.setControl(snapDrive.withTargetDirection(Rotation2d.fromDegrees(desAngle))
      .withVelocityX(drivetrain.getDriveY(-controller.getLeftY()) * stateMachine.getMaxSpeed()) // Drive forward with negative Y (forward)
      .withVelocityY(drivetrain.getDriveX(-controller.getLeftX()) * stateMachine.getMaxSpeed())); // Drive left with negative X (left));

    // SmartDashboard.putNumber("RobotX", currentPos.getX());
    // SmartDashboard.putNumber("RobotY", currentPos.getY());
    // SmartDashboard.putNumber("Rotation", currentPos.getRotation().getDegrees());
    // SmartDashboard.putNumber("DesiredAngle", desAngle);
  }

  @Override
  public void end(boolean interrupted) 
  {
    intake.StopIntake();
  }

  @Override
  public boolean isFinished() 
  {
    {
      return true;
    }
  }
}
