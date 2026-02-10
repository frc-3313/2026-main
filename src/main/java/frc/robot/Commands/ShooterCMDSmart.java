// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands;


import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.LimelightHelpers;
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
  private final PIDController steeringPID;
  private final double kP = 0.1; // Proportional gain
  private final double kI = 0.0; // Integral gain
  private final double kD = 0.0; // Derivative gain
  private final double MaxSpeed; // kSpeedAt12Volts desired top speed
  private final double MaxAngularRate; // 3/4 of a rotation per second max angular velocity
  static final double blueReefCenterX = 176.75 * 0.0254; //4.49 meters
  static final double blueReefCenterY = 158.5 * 0.0254; //4.03 meters
  static final double redReefCenterX = 13.05;
  static final double redReefCenterY = 4.03;
  private StateMachine stateMachine;
  private final CommandXboxController driveController; // Assuming controller is on port 0
  private final SwerveRequest.FieldCentricFacingAngle snapDrive = new FieldCentricFacingAngle();
  private double speed;
  private final SwerveRequest.FieldCentric drive;
  public ShooterCMDSmart(Shooter shooter, Agitator agitator, StateMachine stateMachine, double speed,
   CommandSwerveDrivetrain drivetrain, CommandXboxController driveController, double MaxSpeed, double MaxAngularRate) {
    this.stateMachine = stateMachine;
    this.agitator = agitator;
    this.shooter = shooter;
    this.speed = speed;
    this.steeringPID = new PIDController(kP, kI, kD);
    this.drivetrain = drivetrain;
    this.driveController = driveController;
    this.MaxSpeed = MaxSpeed;
    this.MaxAngularRate = MaxAngularRate;
drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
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
 double tx = LimelightHelpers.getTX(Constants.Limelight.LEFT); // Horizontal offset
    boolean targetVisible = LimelightHelpers.getTV(Constants.Limelight.LEFT);// Target visibility
    Translation2d translation = new Translation2d();  // Adjust as necessary
    if (targetVisible) 
    {
      // Use PID to calculate steering adjustment
      double steeringAdjust = steeringPID.calculate(tx, 0.0); // Aim for zero offset

      // Convert steering adjustment to swerve drive inputs           
      double rotation = MathUtil.clamp(steeringAdjust, -1.0, 1.0); // Ensure rotation speed is within limits
        
      // Drive the swerve robot
      drivetrain.applyRequest(() ->drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(rotation * MaxAngularRate) // Drive counterclockwise with negative X (left)
            );
    } 
    else 
    {
      // Stop if no target is visible
       drivetrain.applyRequest(() ->drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-driveController.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            );
    }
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
   
  

}

