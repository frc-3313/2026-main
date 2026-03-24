// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.AgitatorConstants;

public class Agitator extends SubsystemBase
{
    private final TalonFX agitatorMotor = new TalonFX(AgitatorConstants.agitatorMotor_ID);

    // ── Cached signal ─────────────────────────────────────────────────────
    private final StatusSignal<AngularVelocity> velocitySignal = agitatorMotor.getVelocity();

    // ── Dashboard Notifier — 10 Hz instead of 50 Hz ───────────────────────
    private final Notifier dashboardNotifier = new Notifier(this::updateDashboard);

    public Agitator()
    {
        var talonFXConfiguration = new TalonFXConfiguration();
        talonFXConfiguration.Slot0.kP = AgitatorConstants.kP;
        talonFXConfiguration.Slot0.kI = AgitatorConstants.kI;
        talonFXConfiguration.Slot0.kD = AgitatorConstants.kD;

        var motorConfigs = new MotorOutputConfigs();
        motorConfigs.NeutralMode = NeutralModeValue.Brake;

        agitatorMotor.getConfigurator().apply(talonFXConfiguration);
        agitatorMotor.setNeutralMode(NeutralModeValue.Brake);

        dashboardNotifier.startPeriodic(0.1);
    }

    public void RunAgitator(double speed)
    {
        agitatorMotor.set(-0.6);
    }

    public void StopAgitator()
    {
        agitatorMotor.set(0);
    }

    // ── Dashboard update — called by Notifier at 10 Hz ───────────────────
    private void updateDashboard()
    {
        SmartDashboard.putBoolean("Agitator running", velocitySignal.getValueAsDouble() > 10);
    }

    @Override
    public void periodic()
    {
        // Refresh cached signal once per loop
        BaseStatusSignal.refreshAll(velocitySignal);
    }
}
