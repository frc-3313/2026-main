// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.intakeArmConstants;

import com.ctre.phoenix6.hardware.CANcoder;

public class IntakeArm extends SubsystemBase {

    private final TalonFX masterMotor = new TalonFX(intakeArmConstants.IntakeArm, Constants.CANIVORE);
    private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);
    private final NeutralOut neutralOut = new NeutralOut();
    private double maxAmp = 0;
    private double newTargetPosition = 0;
    private final CANcoder cancoder = new CANcoder(intakeArmConstants.CanCoder, Constants.CANIVORE);

    private boolean isStoppedForSpike = false;

    // ── Cached signals — refreshed once per loop, read everywhere ─────────
    private final StatusSignal<Angle>   armPositionSignal = cancoder.getAbsolutePosition();
    private final StatusSignal<Current> statorCurrentSignal = masterMotor.getStatorCurrent();

    // ── Dashboard Notifier — 10 Hz instead of 50 Hz ───────────────────────
    private final Notifier dashboardNotifier = new Notifier(this::updateDashboard);

    public IntakeArm()
    {
        TalonFXConfiguration masterConfig = new TalonFXConfiguration();
        masterConfig.Feedback.FeedbackRemoteSensorID = cancoder.getDeviceID();
        masterConfig.Feedback.FeedbackSensorSource   = FeedbackSensorSourceValue.RemoteCANcoder;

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

        dashboardNotifier.startPeriodic(0.1);
    }

    // ── Reads cached signal — no extra CAN traffic ────────────────────────
    public double getStatorCurrent()
    {
        return statorCurrentSignal.getValueAsDouble();
    }

    // ── Public API ────────────────────────────────────────────────────────

    public void setHeight(double targetPos)
    {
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

    public double getCurrentPosition() { return masterMotor.getPosition().getValueAsDouble(); }

    public void stop() { masterMotor.stopMotor(); }

    // ── Setpoint checks — read cached cancoder signal, no extra CAN ───────
    public boolean atSetpoint()
    {
        double pos = armPositionSignal.getValueAsDouble();
        return pos > newTargetPosition - .006 && pos < newTargetPosition + .006;
    }

    public boolean atSetpointDown()
    {
        double pos = armPositionSignal.getValueAsDouble();
        return pos > newTargetPosition - .05 && pos < newTargetPosition + .05;
    }

    public double getEncoder() { return armPositionSignal.getValueAsDouble(); }

    // ── Dashboard update — called by Notifier at 10 Hz ───────────────────
    private void updateDashboard()
    {
        SmartDashboard.putNumber("intake arm POS", getEncoder());
        SmartDashboard.putNumber("intake arm set", newTargetPosition);
        SmartDashboard.putNumber("intake Arm current", maxAmp);
    }

    @Override
    public void periodic()
    {
        // Refresh all CAN signals in one batch
        BaseStatusSignal.refreshAll(armPositionSignal, statorCurrentSignal);
        if(getStatorCurrent() > maxAmp)
        {
            maxAmp = getStatorCurrent();
        }

    }

    @Override
    public void simulationPeriodic() {}
}
