// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.constants.*;

public class Climb extends SubsystemBase {

  private final TalonFX LeftClimbMotor = new TalonFX(climbConstants.ClimbMotorLeft, Constants.CANIVORE);
  private final TalonFX RightClimbMotor = new TalonFX(climbConstants.ClimbMotorRight, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagicPosRight = new MotionMagicVoltage(0);
  private final MotionMagicVoltage motionMagicPosLeft = new MotionMagicVoltage(0);

  private final MotionMagicVelocityDutyCycle MotionMagicVelocityRight = new MotionMagicVelocityDutyCycle(0);
  private final MotionMagicVelocityDutyCycle MotionMagicVelocityLeft = new MotionMagicVelocityDutyCycle(0);
  private final DigitalInput LeftLimitSwitch = new DigitalInput(0);
  private final DigitalInput RightLimitSwitch = new DigitalInput(1);

  private double newTargetPositionRight = 0;
  private double newTargetPositionLeft = 0;
  private final StateMachine stateMachine;
  public Climb(StateMachine _stateMachine)  
  {
    stateMachine = _stateMachine;
    TalonFXConfiguration RightConfig = new TalonFXConfiguration();
    
    // Configure PID values
    RightConfig.Slot0.kP = climbConstants.RightkP;
    RightConfig.Slot0.kI = climbConstants.RightkI;
    RightConfig.Slot0.kD = climbConstants.RightkD;
    
    // Configure Motion Magic settings
    RightConfig.MotionMagic.MotionMagicCruiseVelocity = climbConstants.RightCRUISE_VELOCITY;
    RightConfig.MotionMagic.MotionMagicAcceleration = climbConstants.RightACCELERATION;
    
    // 🚨 Configure Soft Limits
    // RightConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    // RightConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = climbConstants.RightMAX_HEIGHT;
    // RightConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    // RightConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = climbConstants.RightMIN_HEIGHT;
    
    RightClimbMotor.getConfigurator().apply(RightConfig);
    RightClimbMotor.setNeutralMode(NeutralModeValue.Brake);
    if(RightLimitSwitch.get())
    {
      RightClimbMotor.setPosition(0);
    }
    else
    {
      RightClimbMotor.setPosition(1000);
    }
    TalonFXConfiguration LeftConfig = new TalonFXConfiguration();
    
    // Configure PID values
    LeftConfig.Slot0.kP = climbConstants.LeftkP;
    LeftConfig.Slot0.kI = climbConstants.LeftkI;
    LeftConfig.Slot0.kD = climbConstants.LeftkD;

    // Configure Motion Magic settings
    LeftConfig.MotionMagic.MotionMagicCruiseVelocity = climbConstants.LeftCRUISE_VELOCITY;
    LeftConfig.MotionMagic.MotionMagicAcceleration = climbConstants.LeftACCELERATION;
    
    // 🚨 Configure Soft Limits
    // LeftConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    // LeftConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = climbConstants.RightMAX_HEIGHT;
    // LeftConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    // LeftConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = climbConstants.RightMIN_HEIGHT;
    
    LeftClimbMotor.getConfigurator().apply(LeftConfig);
    LeftClimbMotor.setNeutralMode(NeutralModeValue.Brake);
    if(LeftLimitSwitch.get())
    {
      LeftClimbMotor.setPosition(0);
    }
    else
    {
      LeftClimbMotor.setPosition(1000);
    }
  }
  public Trigger LeftAtBottom() {
      return new Trigger(LeftLimitSwitch::get);     // true = pressed
      // If your switch is Normally Closed → invert:
      // return new Trigger(() -> !bottomLimitSwitch.get());
  }
  public Trigger RightAtBottom() {
      return new Trigger(RightLimitSwitch::get);   // true = pressed
      // If your switch is Normally Closed → invert:
      // return new Trigger(() -> !bottomLimitSwitch.get());
  }
  public Command SetRightBottom() {
        return Commands.runOnce(() -> setBottomRight(), this);
  }
  public Command SetLeftBottom() {
        return Commands.runOnce(() -> setBottomLeft(), this);
  }
  public void setBottomLeft()
  {
      //LeftClimbMotor.setControl(MotionMagicVelocityLeft.withVelocity(0).withSlot(0));
      LeftClimbMotor.setPosition(0);
  }
    public void setBottomRight()
  {
      //RightClimbMotor.setControl(MotionMagicVelocityRight.withVelocity(0).withSlot(0));
      RightClimbMotor.setPosition(0);
  }
  public void setRightHeight(double targetPos)
  {
    if(targetPos > climbConstants.RightMAX_HEIGHT)
    {
      targetPos = climbConstants.RightMAX_HEIGHT;
    }
    else if (targetPos < climbConstants.RightMIN_HEIGHT) 
    {
      targetPos = climbConstants.RightMIN_HEIGHT;      
    }
    newTargetPositionRight = targetPos;
    RightClimbMotor.setControl(motionMagicPosRight.withPosition(newTargetPositionRight).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));
  }
  public void setLeftHeight(double targetPos)
  {
    if(targetPos > climbConstants.LeftMAX_HEIGHT)
    {
      targetPos = climbConstants.LeftMAX_HEIGHT;
    }
    else if (targetPos < climbConstants.LeftMIN_HEIGHT) 
    {
      targetPos = climbConstants.LeftMIN_HEIGHT;      
    }
    newTargetPositionLeft = targetPos;
    LeftClimbMotor.setControl(motionMagicPosLeft.withPosition(newTargetPositionLeft).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));
  }
  public double getCurrentRightPosition()
  {
    return RightClimbMotor.getPosition().getValueAsDouble();
  }
  public double getCurrentLeftPosition()
  {
    return LeftClimbMotor.getPosition().getValueAsDouble();
  }
  public void setRightSpeed(double speed)
  {
    // if(speed < 0 && RightLimitSwitch.get())
    // {
    //   RightClimbMotor.setControl(MotionMagicVelocityRight.withVelocity(0).withSlot(0));
    // }
    // else
    // {
    
    newTargetPositionRight = speed;
    RightClimbMotor.setControl(MotionMagicVelocityRight.withVelocity(newTargetPositionRight).withSlot(0).withIgnoreSoftwareLimits(true).withOverrideBrakeDurNeutral(true));
    //}

  }
  public void setLeftSpeed(double speed)
  {
    // if(speed < 0 && LeftLimitSwitch.get())
    // {
    //   LeftClimbMotor.setControl(MotionMagicVelocityLeft.withVelocity(0).withSlot(0));
    // }
    // else
    // {
    newTargetPositionLeft = speed;
    LeftClimbMotor.setControl(MotionMagicVelocityLeft.withVelocity(newTargetPositionLeft).withSlot(0).withIgnoreSoftwareLimits(true).withOverrideBrakeDurNeutral(true));
    // }

  }
  public void stop()
  {
    RightClimbMotor.setControl(motionMagicPosRight.withPosition(RightClimbMotor.getPosition().getValue()).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));
    LeftClimbMotor.setControl(motionMagicPosLeft.withPosition(LeftClimbMotor.getPosition().getValue()).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));
  }

  public boolean atSetpoint()
  {
    if(LeftAtSetpoint() && RightAtSetpoint() )
      return true;
    else 
      return false;
  }

  public boolean LeftAtSetpoint()
  {
    if(LeftClimbMotor.getPosition().getValueAsDouble() > newTargetPositionLeft - .1 &&
    LeftClimbMotor.getPosition().getValueAsDouble() < newTargetPositionLeft + .1 )
      return true;
    else 
      return false;
  }
  public boolean RightAtSetpoint()
  {
    if(RightClimbMotor.getPosition().getValueAsDouble() > newTargetPositionRight - .1 &&
       RightClimbMotor.getPosition().getValueAsDouble() < newTargetPositionRight + .1 )
      return true;
    else 
      return false;
  }
  @Override
  public void periodic() 
  {
    
    SmartDashboard.putNumber("Right CLimb set", newTargetPositionRight);
    SmartDashboard.putNumber("Right Climb Pos", getCurrentRightPosition());
    SmartDashboard.putNumber("Left CLimb set", newTargetPositionLeft);
    SmartDashboard.putNumber("Left Climb Pos", getCurrentLeftPosition());
    SmartDashboard.putBoolean("Left Climb Limit", LeftLimitSwitch.get());
    SmartDashboard.putBoolean("Right Climb Limit", RightLimitSwitch.get());

  }

  @Override
  public void simulationPeriodic() {
  }
}