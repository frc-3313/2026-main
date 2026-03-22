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

  // --- Current spike detection constants ---
  // Tune CURRENT_THRESHOLD to just above your normal peak current while moving
  private static final double CURRENT_THRESHOLD = 40.0;   // Amps - adjust for your mechanism
  // How many consecutive periodic loops above threshold before we stop (20ms * 5 = 100ms)
  private static final int    SPIKE_COUNT_LIMIT = 5;
  // How long to stay stopped before allowing movement again (loops, 20ms each)
  private static final int    COOLDOWN_LOOPS    = 50;     // 1 second cooldown

  private int    currentSpikeCount  = 0;
  private int    cooldownCounter    = 0;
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

  // ---------------------------------------------------------------
  // Core spike-detection logic — call this every periodic loop
  // ---------------------------------------------------------------
  private void updateCurrentSpikeDetection()
  {
    // StatorCurrent = current into the motor windings, best for detecting mechanical load
    double statorCurrent = masterMotor.getStatorCurrent().getValueAsDouble();

    // if (isStoppedForSpike)
    // {
    //   // Count down the cooldown before allowing movement again
    //   cooldownCounter--;
    //   if (cooldownCounter <= 0)
    //   {
    //     isStoppedForSpike = false;
    //     currentSpikeCount = 0;
    //   }
    // }
    // else
    // {
    //   // Accumulate consecutive samples above threshold
    //   if (statorCurrent > CURRENT_THRESHOLD)
    //   {
    //     currentSpikeCount++;
    //     if (currentSpikeCount >= SPIKE_COUNT_LIMIT)
    //     {
    //       // Confirmed spike — stop and enter cooldown
    //       masterMotor.setControl(neutralOut);   // holds brake mode, no active torque
    //       isStoppedForSpike = true;
    //       cooldownCounter   = COOLDOWN_LOOPS;
    //       currentSpikeCount = 0;
    //     }
    //   }
    //   else
    //   {
    //     // Reset counter if current drops back below threshold
    //     currentSpikeCount = 0;
    //   }
    // }

    // Telemetry for tuning
    SmartDashboard.putNumber("IntakeArm Stator Current", statorCurrent);
    SmartDashboard.putBoolean("IntakeArm Spike Stopped",  isStoppedForSpike);
    SmartDashboard.putNumber("IntakeArm Spike Count",     currentSpikeCount);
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

  /** Manually clear a spike stop — useful if the driver needs to override. */
  public void clearSpikeStop()
  {
    isStoppedForSpike = false;
    currentSpikeCount = 0;
    cooldownCounter   = 0;
  }

  public boolean isSpikeStop() { return isStoppedForSpike; }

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
    updateCurrentSpikeDetection();   // <-- runs every 20 ms loop

    SmartDashboard.putNumber("intake arm POS", getEncoder());
    SmartDashboard.putNumber("intake arm set", newTargetPosition);
  }

  @Override
  public void simulationPeriodic() {}
}