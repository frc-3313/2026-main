
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import frc.robot.constants.AgitatorConstants;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DigitalInput;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.StateMachine;
import frc.robot.constants.Constants;


public class Agitator extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX agitatorMotor = new TalonFX(AgitatorConstants.agitatorMotor_ID, Constants.CANIVORE);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final MotionMagicVelocityDutyCycle motionMagic2 = new MotionMagicVelocityDutyCycle(0);
  private StateMachine stateMachine;


  public Agitator(StateMachine stateMachine) 
  {
    this.stateMachine = stateMachine;
    var TalonFXConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TalonFXConfiguration.Slot0.kP = AgitatorConstants.kP;
    TalonFXConfiguration.Slot0.kI = AgitatorConstants.kI;
    TalonFXConfiguration.Slot0.kD = AgitatorConstants.kD;
    
    // Configure Motion Magic settings
    TalonFXConfiguration.MotionMagic.MotionMagicCruiseVelocity = AgitatorConstants.CRUISE_VELOCITY;
    TalonFXConfiguration.MotionMagic.MotionMagicAcceleration = AgitatorConstants.ACCELERATION;
      

    var motorConfigs = new MotorOutputConfigs();
    motorConfigs.NeutralMode = NeutralModeValue.Brake;
    agitatorMotor.getConfigurator().apply(TalonFXConfiguration);
    agitatorMotor.setNeutralMode(NeutralModeValue.Brake);

  }

  public void RunAgitator(double speed)
  {
    agitatorMotor.setControl(motionMagic2.withVelocity(speed).withSlot(0));

    //intakeMotor.set(speed);
   
  }
  public void StopAgitator()
  {
    var targetPos = agitatorMotor.getPosition().getValueAsDouble();
    agitatorMotor.setControl(motionMagic.withPosition(targetPos-.2).withSlot(0).withIgnoreHardwareLimits(true).withOverrideBrakeDurNeutral(true));

  }

  @Override
  public void periodic() 
  {
    
    if(agitatorMotor.getVelocity().getValueAsDouble() > 10)
    {
      SmartDashboard.putBoolean("Agitator running", true);
    }
    else
    {
      SmartDashboard.putBoolean("Agitator running", false);
    }

   
    
  }

}