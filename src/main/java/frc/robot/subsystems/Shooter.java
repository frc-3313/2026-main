
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.constants.*;


public class Shooter extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX shooterMotor = new TalonFX(shooterConstants.ShooterLeft, Constants.CANIVORE);
  private final TalonFX shooterMotorTwo = new TalonFX(shooterConstants.ShooterRight, Constants.CANIVORE);
  private final TalonFX indexerMotorTop = new TalonFX(shooterConstants.IndexerTop, Constants.CANIVORE);
  private final TalonFX indexerMotorBottom = new TalonFX(shooterConstants.IndexerBotom, Constants.CANIVORE);

  private final MotionMagicVelocityDutyCycle shooterMotionMagic = new MotionMagicVelocityDutyCycle(0);
  private final MotionMagicVelocityDutyCycle indexerMotionMagic = new MotionMagicVelocityDutyCycle(0);
  private final MotionMagicVelocityDutyCycle indexerMotionMagic2 = new MotionMagicVelocityDutyCycle(0);


  private double shootersetspeed = 0;
  private StateMachine stateMachine;


  public Shooter(StateMachine stateMachine) 
  {
    this.stateMachine = stateMachine;
    var ShooterConfiguration = new TalonFXConfiguration();
    // Configure PID values
    ShooterConfiguration.Slot0.kP = shooterConstants.ShooterkP;
    ShooterConfiguration.Slot0.kI = shooterConstants.ShooterkI;
    ShooterConfiguration.Slot0.kD = shooterConstants.ShooterkD;
    
    // Configure Motion Magic settings
    ShooterConfiguration.MotionMagic.MotionMagicCruiseVelocity = shooterConstants.ShooterCRUISE_VELOCITY;
    ShooterConfiguration.MotionMagic.MotionMagicAcceleration = shooterConstants.ShooterACCELERATION;
    ShooterConfiguration.MotionMagic.MotionMagicJerk = shooterConstants.ShooterJerk;
      
    shooterMotor.getConfigurator().apply(ShooterConfiguration);
    shooterMotor.setNeutralMode(NeutralModeValue.Coast);
    shooterMotorTwo.getConfigurator().apply(ShooterConfiguration);
    shooterMotorTwo.setNeutralMode(NeutralModeValue.Coast);
    shooterMotorTwo.setControl(new Follower(shooterConstants.ShooterRight, MotorAlignmentValue.Opposed));

    var TopIndexerConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TopIndexerConfiguration.Slot0.kP = shooterConstants.IndexerTopkP;
    TopIndexerConfiguration.Slot0.kI = shooterConstants.IndexerTopkI;
    TopIndexerConfiguration.Slot0.kD = shooterConstants.IndexerTopkD;
    
    // Configure Motion Magic settings
    TopIndexerConfiguration.MotionMagic.MotionMagicCruiseVelocity = shooterConstants.IndexerTopCRUISE_VELOCITY;
    TopIndexerConfiguration.MotionMagic.MotionMagicAcceleration = shooterConstants.IndexerTopACCELERATION;
    TopIndexerConfiguration.MotionMagic.MotionMagicJerk = shooterConstants.IndexerTopJerk;
    indexerMotorTop.getConfigurator().apply(TopIndexerConfiguration);
    indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);
    var BottomIndexerConfiguration = new TalonFXConfiguration();
    // Configure PID values
    BottomIndexerConfiguration.Slot0.kP = shooterConstants.IndexerBottomkP;
    BottomIndexerConfiguration.Slot0.kI = shooterConstants.IndexerBottomkI;
    BottomIndexerConfiguration.Slot0.kD = shooterConstants.IndexerBottomkD;
    
    // Configure Motion Magic settings
    BottomIndexerConfiguration.MotionMagic.MotionMagicCruiseVelocity = shooterConstants.IndexerBottomCRUISE_VELOCITY;
    BottomIndexerConfiguration.MotionMagic.MotionMagicAcceleration = shooterConstants.IndexerBottomACCELERATION;
    BottomIndexerConfiguration.MotionMagic.MotionMagicJerk = shooterConstants.IndexerBottomJerk;
    indexerMotorBottom.getConfigurator().apply(BottomIndexerConfiguration);
    indexerMotorBottom.setNeutralMode(NeutralModeValue.Brake);
  }

  public void RunShooter(double speed)
  {
    shooterMotor.setControl(shooterMotionMagic.withVelocity(speed).withSlot(0));
    shootersetspeed = speed;
   
  }
  public void StopShooter()
  {
    shooterMotor.setControl(shooterMotionMagic.withVelocity(0).withSlot(0));

  }

   public void RunIndexer(double TopSpeed, double BottomSpeed)
  {
    indexerMotorTop.setControl(indexerMotionMagic.withVelocity(TopSpeed).withSlot(0));
    indexerMotorBottom.setControl(indexerMotionMagic.withVelocity(BottomSpeed).withSlot(0));

   
  }
  public void StopIndexer()
  {
    indexerMotorTop.setControl(indexerMotionMagic.withVelocity(0).withSlot(0));
    indexerMotorBottom.setControl(indexerMotionMagic2.withVelocity(0).withSlot(0));


  }
  public boolean ShooterAtSpeed(double targetSpeed)
  {
    return Math.abs(shooterMotor.getVelocity().getValueAsDouble() - targetSpeed) < 100; // Allow 100 RPM tolerance
  }
  @Override
  public void periodic() 
  {
    
     SmartDashboard.putNumber("shooterset",shootersetspeed); 
     SmartDashboard.putNumber("shooterspeed",shooterMotor.getVelocity().getValueAsDouble()); 

  }

}