// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import javax.lang.model.util.ElementScanner14;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.hardware.CANcoder;
import frc.robot.constants.Constants;
import frc.robot.constants.intakeArmConstants;

public class IntakeArm extends SubsystemBase {

  private final TalonFX masterMotor = new TalonFX(intakeArmConstants.IntakeArm, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  
  private double newTargetPosition = 0;
  private final StateMachine stateMachine;
  private final CANcoder cancoder = new CANcoder(intakeArmConstants.CanCoder, Constants.CANIVORE);
  private final PositionVoltage m_request = new PositionVoltage(0).withSlot(0);
  public IntakeArm(StateMachine _stateMachine) 
  {
    //26//45//147
    stateMachine = _stateMachine;
    TalonFXConfiguration masterConfig = new TalonFXConfiguration();
    masterConfig.Feedback.FeedbackRemoteSensorID = cancoder.getDeviceID();
    masterConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    var toApply = new CANcoderConfiguration();
    toApply.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
    /* User can change the configs if they want, or leave it empty for factory-default */
    cancoder.getConfigurator().apply(toApply);
    // Configure PID values
    masterConfig.Slot0.kP = intakeArmConstants.kP;
    masterConfig.Slot0.kI = intakeArmConstants.kI;
    masterConfig.Slot0.kD = intakeArmConstants.kD;
    // Configure Motion Magic settings
    masterConfig.MotionMagic.MotionMagicCruiseVelocity = intakeArmConstants.CRUISE_VELOCITY;
    masterConfig.MotionMagic.MotionMagicAcceleration = intakeArmConstants.ACCELERATION;
    masterConfig.TorqueCurrent.PeakReverseTorqueCurrent = 800;  
    masterConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    
    masterMotor.getConfigurator().apply(masterConfig);

    masterMotor.setNeutralMode(NeutralModeValue.Brake);
  }

  public void setHeight(double targetPos)
  {
    if(targetPos > intakeArmConstants.heightMAX)
    {
      targetPos = intakeArmConstants.heightMAX;
    }
    else if(targetPos < intakeArmConstants.heightMIN)
    {
      targetPos = intakeArmConstants.heightMIN;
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
    if(cancoder.getAbsolutePosition().getValueAsDouble() > newTargetPosition - .006 &&
    cancoder.getAbsolutePosition().getValueAsDouble() < newTargetPosition + .006 )
      return true;
    else 
      return false;
  }

  @Override
  public void periodic() 
  {
    SmartDashboard.putNumber("intake arm POS", getEncoder());
    SmartDashboard.putNumber("intake arm set", newTargetPosition);

  }
  public double getEncoder()
  {
    return cancoder.getAbsolutePosition().getValueAsDouble();
  }
  @Override
  public void simulationPeriodic() {
  }
}