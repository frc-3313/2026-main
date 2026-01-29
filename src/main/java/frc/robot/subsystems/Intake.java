
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import frc.robot.constants.Constants;
import frc.robot.constants.intakeConstants;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DigitalInput;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.StateMachine;


public class Intake extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX intakeMotor = new TalonFX(intakeConstants.intake, Constants.CANIVORE);
  private final TalonFX intakeMotorTwo = new TalonFX(intakeConstants.intakeTwo, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final MotionMagicVelocityDutyCycle motionMagic2 = new MotionMagicVelocityDutyCycle(0);
  private StateMachine stateMachine;


  public Intake(StateMachine stateMachine) 
  {
    this.stateMachine = stateMachine;
    var TalonFXConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TalonFXConfiguration.Slot0.kP = intakeConstants.kP;
    TalonFXConfiguration.Slot0.kI = intakeConstants.kI;
    TalonFXConfiguration.Slot0.kD = intakeConstants.kD;
    
    // Configure Motion Magic settings
    TalonFXConfiguration.MotionMagic.MotionMagicCruiseVelocity = intakeConstants.CRUISE_VELOCITY;
    TalonFXConfiguration.MotionMagic.MotionMagicAcceleration = intakeConstants.ACCELERATION;
      

    var motorConfigs = new MotorOutputConfigs();
    motorConfigs.NeutralMode = NeutralModeValue.Brake;
    intakeMotor.getConfigurator().apply(TalonFXConfiguration);
    intakeMotor.setNeutralMode(NeutralModeValue.Brake);
    intakeMotorTwo.getConfigurator().apply(motorConfigs);
    intakeMotorTwo.setNeutralMode(NeutralModeValue.Brake);
    intakeMotorTwo.setControl(new Follower(intakeConstants.intakeTwo, MotorAlignmentValue.Opposed));
  }

  public void RunIntake(double speed)
  {
    intakeMotor.setControl(motionMagic2.withVelocity(speed).withSlot(0));
    
    //intakeMotor.set(speed);
   
  }
  public void StopIntake()
  {
    var targetPos = intakeMotor.getPosition().getValueAsDouble();
    intakeMotor.setControl(motionMagic.withPosition(targetPos-.2).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));

  }

  @Override
  public void periodic() 
  {
    
    if(intakeMotor.getVelocity().getValueAsDouble() > 10)
    {
      SmartDashboard.putBoolean("Intake running", true);
    }
    else
    {
      SmartDashboard.putBoolean("Intake running", false);
    }

    
  }

}