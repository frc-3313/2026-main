
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import frc.robot.constants.Constants;
import frc.robot.constants.intakeConstants;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


public class Intake extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX intakeMotorLeft = new TalonFX(intakeConstants.intakeLeft, Constants.CANIVORE);
  private final TalonFX intakeMotorRight = new TalonFX(intakeConstants.intakeRight, Constants.CANIVORE);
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
    motorConfigs.NeutralMode = NeutralModeValue.Coast;
    intakeMotorLeft.getConfigurator().apply(TalonFXConfiguration);
    intakeMotorLeft.setNeutralMode(NeutralModeValue.Coast);
    intakeMotorRight.getConfigurator().apply(motorConfigs);
    intakeMotorRight.setNeutralMode(NeutralModeValue.Coast);
    intakeMotorRight.setControl(new Follower(intakeConstants.intakeLeft, MotorAlignmentValue.Opposed));
  }

  public void RunIntake(double speed)
  {
    intakeMotorLeft.setControl(motionMagic2.withVelocity(speed).withSlot(0));
    
    //intakeMotor.set(speed);
   
  }
  public void StopIntake()
  {
    intakeMotorLeft.setControl(motionMagic2.withVelocity(0).withSlot(0));

  }

  @Override
  public void periodic() 
  {
    
    if(intakeMotorLeft.getVelocity().getValueAsDouble() > 10)
    {
      SmartDashboard.putBoolean("Intake running", true);
    }
    else
    {
      SmartDashboard.putBoolean("Intake running", false);
    }

    
  }

}