
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import frc.robot.constants.shooterConstants;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DigitalInput;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.*;


public class Shooter extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX shooterMotor = new TalonFX(shooterConstants.Shooter, Constants.CANIVORE);
  private final TalonFX shooterMotorTwo = new TalonFX(shooterConstants.ShooterTwo, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final MotionMagicVelocityDutyCycle motionMagic2 = new MotionMagicVelocityDutyCycle(0);
  private StateMachine stateMachine;


  public Shooter(StateMachine stateMachine) 
  {
    this.stateMachine = stateMachine;
    var TalonFXConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TalonFXConfiguration.Slot0.kP = Constants.Coral.Shooter;
    TalonFXConfiguration.Slot0.kI = Constants.Coral.Shooter;
    TalonFXConfiguration.Slot0.kD = Constants.Coral.Shooter;
    
    // Configure Motion Magic settings
    TalonFXConfiguration.MotionMagic.MotionMagicCruiseVelocity = Constants.Coral.Shooter;
    TalonFXConfiguration.MotionMagic.MotionMagicAcceleration = Constants.Coral.Shooter;
      
//mhaettet
    var motorConfigs = new MotorOutputConfigs();
    motorConfigs.NeutralMode = NeutralModeValue.Brake;
    shooterMotor.getConfigurator().apply(TalonFXConfiguration);
    shooterMotor.setNeutralMode(NeutralModeValue.Brake);
    shooterMotorTwo.getConfigurator().apply(motorConfigs);
    shooterMotorTwo.setNeutralMode(NeutralModeValue.Brake);
    shooterMotorTwo.setControl(new Follower(Constants.Coral.Shooter, true));
  }

  public void RunShooter(double speed)
  {
    shooterMotor.setControl(motionMagic2.withVelocity(speed).withSlot(0));
    
    //intakeMotor.set(speed);
   
  }
  public void StopShooter()
  {
    var targetPos = shooterMotor.getPosition().getValueAsDouble();
    intakeMotor.setControl(motionMagic.withPosition(targetPos-.2).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));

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

    
  }

}