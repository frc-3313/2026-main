// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.intakeConstants;

public class Intake extends SubsystemBase
{
    private final TalonFX intakeMotorLeft  = new TalonFX(intakeConstants.intakeLeft,  Constants.CANIVORE);
    private final TalonFX intakeMotorRight = new TalonFX(intakeConstants.intakeRight, Constants.CANIVORE);
    // ── Cached signal ─────────────────────────────────────────────────────

    public Intake()
    {
        var talonFXConfiguration = new TalonFXConfiguration();
        talonFXConfiguration.Slot0.kP = intakeConstants.kP;
        talonFXConfiguration.Slot0.kI = intakeConstants.kI;
        talonFXConfiguration.Slot0.kD = intakeConstants.kD;
        var motorConfigs = new MotorOutputConfigs();
        motorConfigs.NeutralMode = NeutralModeValue.Coast;

        intakeMotorLeft.getConfigurator().apply(talonFXConfiguration);
        intakeMotorLeft.setNeutralMode(NeutralModeValue.Coast);
        intakeMotorRight.getConfigurator().apply(motorConfigs);
        intakeMotorRight.setNeutralMode(NeutralModeValue.Coast);
        intakeMotorRight.setControl(new Follower(intakeConstants.intakeLeft, MotorAlignmentValue.Opposed));
    }

    public void RunIntake(double speed)
    {
        intakeMotorLeft.set(speed);
    }

    public void StopIntake()
    {
        intakeMotorLeft.set(0);
    }

    @Override
    public void periodic()
    {
        // Refresh cached signal once per loop
    }
}
