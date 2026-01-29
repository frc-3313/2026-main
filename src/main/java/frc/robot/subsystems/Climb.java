// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.StateMachine;

public class Climb extends SubsystemBase {

  private final TalonFX masterMotor = new TalonFX(climbConstants.ClimbMotor1, Constants.CANIVORE);
  private final TalonFX slaveMotor = new TalonFX(climbConstants.ClimbMotor2, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final PositionVoltage m_request = new PositionVoltage(0).withSlot(0);
  private double newTargetPosition = 0;
  private final StateMachine stateMachine;
  public Climb(StateMachine _stateMachine)  
  {
    stateMachine = _stateMachine;
    TalonFXConfiguration masterConfig = new TalonFXConfiguration();
    
    // Configure PID values
    masterConfig.Slot0.kP = climbConstants.kP;
    masterConfig.Slot0.kI = climbConstants.kI;
    masterConfig.Slot0.kD = climbConstants.kD;
    
    // Configure Motion Magic settings
    masterConfig.MotionMagic.MotionMagicCruiseVelocity = climbConstants.CRUISE_VELOCITY;
    masterConfig.MotionMagic.MotionMagicAcceleration = climbConstants.ACCELERATION;
    
    // 🚨 Configure Soft Limits
    masterConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    masterConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = climbConstants.MAX_HEIGHT;
    masterConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    masterConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = -5;
    
    masterMotor.getConfigurator().apply(masterConfig);

    masterMotor.setNeutralMode(NeutralModeValue.Brake);
    slaveMotor.setNeutralMode(NeutralModeValue.Brake);
    masterMotor.setPosition(0);
    slaveMotor.setControl(new Follower(climbConstants.ClimbMotor1, MotorAlignmentValue.Opposed));
  }

  public void setHeight(double targetPos)
  {
    if(targetPos > climbConstants.MAX_HEIGHT)
    {
      targetPos = climbConstants.MAX_HEIGHT;
    }
    else if (targetPos < climbConstants.MIN_HEIGHT) 
    {
      targetPos = climbConstants.MIN_HEIGHT;      
    }
    newTargetPosition = targetPos;
    masterMotor.setControl(motionMagic.withPosition(newTargetPosition).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));
  }

  public double getCurrentPosition()
  {
    return masterMotor.getPosition().getValueAsDouble();
  }

  public void stop()
  {
    masterMotor.stopMotor();
  }

  public boolean atSetpoint()
  {
    if(masterMotor.getPosition().getValueAsDouble() > newTargetPosition - .1 &&
    masterMotor.getPosition().getValueAsDouble() < newTargetPosition + .1 )
      return true;
    else 
      return false;
  }

  @Override
  public void periodic() {
    //SmartDashboard.putNumber("Elevator set", m_request.Position);
    //SmartDashboard.putNumber("Elevator current", getCurrentPosition());
    if(getCurrentPosition() > 30)
    {
      stateMachine.setElevRaised(true);
    }
    else
    {
      stateMachine.setElevRaised(false);
    }
  }

  @Override
  public void simulationPeriodic() {
  }
}