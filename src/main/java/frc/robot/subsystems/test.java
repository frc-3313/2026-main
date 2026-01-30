
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DigitalInput;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


public class test extends SubsystemBase 
{

  //Intake Motor Setup
  private final TalonFX intakeMotor = new TalonFX(40);
  private DigitalInput coralPartiallyAcquired = new DigitalInput(0);
  private DigitalInput coralFullyAcquired = new DigitalInput(1);
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
  private final MotionMagicVelocityDutyCycle motionMagic2 = new MotionMagicVelocityDutyCycle(0);
      public static final double kP = 4.8;
      public static final double kI = 0.00001;
      public static final double kD = 0.1;
     public static final double CRUISE_VELOCITY = 2000;  // Units per 100ms
      public static final double ACCELERATION = 480;  
  public test() 
  {
    var TalonFXConfiguration = new TalonFXConfiguration();
    // Configure PID values
    TalonFXConfiguration.Slot0.kP = kP;
    TalonFXConfiguration.Slot0.kI = kI;
    TalonFXConfiguration.Slot0.kD = kD;
    
    // Configure Motion Magic settings
    TalonFXConfiguration.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
    TalonFXConfiguration.MotionMagic.MotionMagicAcceleration = ACCELERATION;
      

    var motorConfigs = new MotorOutputConfigs();
    motorConfigs.NeutralMode = NeutralModeValue.Brake;
    intakeMotor.getConfigurator().apply(TalonFXConfiguration);
    intakeMotor.setNeutralMode(NeutralModeValue.Coast);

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