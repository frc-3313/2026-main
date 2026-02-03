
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
  private final TalonFX shooterMotor = new TalonFX(shooterConstants.Shooter, Constants.CANIVORE);
  private final TalonFX shooterMotorTwo = new TalonFX(shooterConstants.ShooterTwo, Constants.CANIVORE);
  private final TalonFX indexerMotor = new TalonFX(shooterConstants.Indexer, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final MotionMagicVelocityDutyCycle motionMagic2 = new MotionMagicVelocityDutyCycle(0);
  private double shootersetspeed = 0;
  private StateMachine stateMachine;


  public Shooter(StateMachine stateMachine) 
  {
    this.stateMachine = stateMachine;
    var TalonFXConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TalonFXConfiguration.Slot0.kP = shooterConstants.kP;
    TalonFXConfiguration.Slot0.kI = shooterConstants.kI;
    TalonFXConfiguration.Slot0.kD = shooterConstants.kD;
    
    // Configure Motion Magic settings
    TalonFXConfiguration.MotionMagic.MotionMagicCruiseVelocity = shooterConstants.CRUISE_VELOCITY;
    TalonFXConfiguration.MotionMagic.MotionMagicAcceleration = shooterConstants.ACCELERATION;
      
//mhaettet
    var motorConfigs = new MotorOutputConfigs();
    motorConfigs.NeutralMode = NeutralModeValue.Coast;
    shooterMotor.getConfigurator().apply(TalonFXConfiguration);
    shooterMotor.setNeutralMode(NeutralModeValue.Coast);
    shooterMotorTwo.getConfigurator().apply(motorConfigs);
    shooterMotorTwo.setNeutralMode(NeutralModeValue.Coast);
    shooterMotorTwo.setControl(new Follower(shooterConstants.Shooter, MotorAlignmentValue.Opposed));
    indexerMotor.getConfigurator().apply(TalonFXConfiguration);
    indexerMotor.setNeutralMode(NeutralModeValue.Brake);

  }

  public void RunShooter(double speed)
  {
    shooterMotor.setControl(motionMagic2.withVelocity(speed).withSlot(0));
    shootersetspeed = speed;
   
  }
  public void StopShooter()
  {
    var targetPos = shooterMotor.getPosition().getValueAsDouble();
    shooterMotor.setControl(motionMagic.withPosition(targetPos-.2).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));

  }

   public void RunIndexer(double speed)
  {
    indexerMotor.setControl(motionMagic2.withVelocity(speed).withSlot(0));
   
  }
  public void StopIndexer()
  {
     var targetPos = indexerMotor.getPosition().getValueAsDouble();
     indexerMotor.setControl(motionMagic.withPosition(targetPos-.2).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));

  }
public boolean ShooterAtSpeed(double targetSpeed)
  {
    return Math.abs(shooterMotor.getVelocity().getValueAsDouble() - targetSpeed) < 100; // Allow 100 RPM tolerance
  }
  @Override
  public void periodic() 
  {
    
    if(shooterMotor.getVelocity().getValueAsDouble() > 10)
    {
      SmartDashboard.putBoolean("Shooter running", true);
    }
    else
    {
      SmartDashboard.putBoolean("Shooter running", false);
    }
     if(indexerMotor.getVelocity().getValueAsDouble() > 10)
     {
       SmartDashboard.putBoolean("Indexer running", true);
     }
     else
     {
       SmartDashboard.putBoolean("Indexer running", false);
     }
   SmartDashboard.putNumber("shooterset",shootersetspeed); 
  }

}