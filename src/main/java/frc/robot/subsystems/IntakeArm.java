// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.intakeArmConstants;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.StateMachine;

public class IntakeArm extends SubsystemBase {

  private final TalonFX masterMotor = new TalonFX(intakeArmConstants.IntakeArm, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);

  private double newTargetPosition = 0;
  private final StateMachine stateMachine;
  private DutyCycleEncoder thruBore;
  private final PositionVoltage m_request = new PositionVoltage(0).withSlot(0);
  public IntakeArm(StateMachine _stateMachine) 
  {
    //26//45//147
    stateMachine = _stateMachine;
    TalonFXConfiguration masterConfig = new TalonFXConfiguration();
    thruBore = new DutyCycleEncoder(2,360,320);
    // Configure PID values
    masterConfig.Slot0.kP = intakeArmConstants.kP;
    masterConfig.Slot0.kI = intakeArmConstants.kI;
    masterConfig.Slot0.kD = intakeArmConstants.kD;
    // Configure Motion Magic settings
    masterConfig.MotionMagic.MotionMagicCruiseVelocity = intakeArmConstants.CRUISE_VELOCITY;
    masterConfig.MotionMagic.MotionMagicAcceleration = intakeArmConstants.ACCELERATION;
    masterConfig.TorqueCurrent.PeakReverseTorqueCurrent = 800;  
    
    masterMotor.getConfigurator().apply(masterConfig);

    masterMotor.setNeutralMode(NeutralModeValue.Brake);
    masterMotor.setPosition(320);
  }

  public void setSpeed(double speed, double pos)
  {
    newTargetPosition = pos;
    masterMotor.set(-speed);
  }
  public void setHeight(double targetPos)
  {
    if(targetPos > intakeArmConstants.heightMAX)
    {
      targetPos = intakeArmConstants.heightMAX;
    }
    else if (targetPos < intakeArmConstants.heightMIN) 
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
    if(thruBore.get() > newTargetPosition - .1 &&
    thruBore.get() < newTargetPosition + .1 )
      return true;
    else 
      return false;
  }

  @Override
  public void periodic() 
  {
    //SmartDashboard.putNumber("CLimer POS", getEncoder());
    //SmartDashboard.putNumber("CLimer set", newTargetPosition);

  }
  public double getEncoder()
  {
    return thruBore.get();
  }
  @Override
  public void simulationPeriodic() {
  }
}