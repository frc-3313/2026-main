// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.intakeArmConstants;

import com.ctre.phoenix6.hardware.CANcoder;

public class IntakeArm extends SubsystemBase {

  private final TalonFX masterMotor = new TalonFX(intakeArmConstants.IntakeArm,  Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final NeutralOut neutralOut = new NeutralOut();
  
  private double newTargetPosition = 0;
  private final CANcoder cancoder = new CANcoder(intakeArmConstants.CanCoder, Constants.CANIVORE);

  private boolean isStoppedForSpike = false;

  public IntakeArm() 
  {
    TalonFXConfiguration masterConfig = new TalonFXConfiguration();
    masterConfig.Feedback.FeedbackRemoteSensorID = cancoder.getDeviceID();
    masterConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    var toApply = new CANcoderConfiguration();
    toApply.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
    cancoder.getConfigurator().apply(toApply);

    masterConfig.Slot0.kP = intakeArmConstants.kP;
    masterConfig.Slot0.kI = intakeArmConstants.kI;
    masterConfig.Slot0.kD = intakeArmConstants.kD;

    masterConfig.MotionMagic.MotionMagicCruiseVelocity = intakeArmConstants.CRUISE_VELOCITY;
    masterConfig.MotionMagic.MotionMagicAcceleration   = intakeArmConstants.ACCELERATION;
    masterConfig.TorqueCurrent.PeakReverseTorqueCurrent = 800;  
    masterConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    
    masterMotor.getConfigurator().apply(masterConfig);
    masterMotor.setNeutralMode(NeutralModeValue.Brake);
  }

  public double getStatorCurrent() 
  { 
    return masterMotor.getStatorCurrent().getValueAsDouble(); 
  }


  // ---------------------------------------------------------------
  // Public API
  // ---------------------------------------------------------------

  public void setHeight(double targetPos)
  {
    // Don't send a new motion profile if we're in spike-stop cooldown
    if (isStoppedForSpike) return;

    if      (targetPos > intakeArmConstants.heightMAX) targetPos = intakeArmConstants.heightMAX;
    else if (targetPos < intakeArmConstants.heightMIN) targetPos = intakeArmConstants.heightMIN;

    newTargetPosition = targetPos;
    masterMotor.setControl(
      motionMagic.withPosition(newTargetPosition)
                 .withSlot(0)
                 .withIgnoreHardwareLimits(true)
                 .withOverrideBrakeDurNeutral(true)
    );
  }



  public double getCurrentPosition()  { return masterMotor.getPosition().getValueAsDouble(); }

  public void stop() { masterMotor.stopMotor(); }

  public boolean atSetpoint()
  {
    double pos = cancoder.getAbsolutePosition().getValueAsDouble();
    return pos > newTargetPosition - .006 && pos < newTargetPosition + .006;
  }

  public boolean atSetpointDown()
  {
    double pos = cancoder.getAbsolutePosition().getValueAsDouble();
    return pos > newTargetPosition - .05 && pos < newTargetPosition + .05;
  }

  public double getEncoder() { return cancoder.getAbsolutePosition().getValueAsDouble(); }

  @Override
  public void periodic() 
  {

    SmartDashboard.putNumber("intake arm POS", getEncoder());
    SmartDashboard.putNumber("intake arm set", newTargetPosition);
  }

  @Override
  public void simulationPeriodic() {}
}