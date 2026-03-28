// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.Notifier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Shooter extends SubsystemBase {

    // ── Constants ─────────────────────────────────────────────────────────
    private static final int    SHOOTER_LEFT              = 31;
    private static final int    SHOOTER_RIGHT             = 32;
    private static final int    INDEXER_TOP               = 34;

    private static final double SHOOTER_kP                = .7;
    private static final double SHOOTER_kI                = 0.0;
    private static final double SHOOTER_kD                = 0.0;
    private static final double SHOOTER_kV                = 0.113;
    private static final double SHOOTER_ACCELERATION      = 800.0;
    private static final double SHOOTER_JERK              = 0.0;

    private static final double SHOOTER_CRUISE_VELOCITY   = -4000.0;
    private static final double SHOOTER_PASS_SPEED        = -3000.0;


    // ── Hardware ──────────────────────────────────────────────────────────
    private final TalonFX shooterMotorRight = new TalonFX(SHOOTER_RIGHT, CANBus.roboRIO());
    private final TalonFX shooterMotorLeft  = new TalonFX(SHOOTER_LEFT,  CANBus.roboRIO());
    private final TalonFX indexerMotorTop   = new TalonFX(INDEXER_TOP,   CANBus.roboRIO());

    private final DigitalInput shooterBeamBreak = new DigitalInput(2);

    // ── Cached signals — refreshed once per loop with refreshAll() ────────
    private final StatusSignal<AngularVelocity> shooterVelocitySignal = shooterMotorRight.getVelocity();
    private final StatusSignal<AngularVelocity> indexerVelocitySignal = indexerMotorTop.getVelocity();

    // ── Control requests ──────────────────────────────────────────────────
    private final MotionMagicVelocityVoltage shooterVelocityRequest =
        new MotionMagicVelocityVoltage(0).withSlot(0);
    private final CoastOut coastOut = new CoastOut();

    // ── State ─────────────────────────────────────────────────────────────
    private double targetShooterRPM = 0;

    // ── Dashboard Notifier — runs at 10 Hz instead of 50 Hz ──────────────
    private final Notifier dashboardNotifier = new Notifier(this::updateDashboard);

    // ── Constructor ───────────────────────────────────────────────────────
    public Shooter()
    {
        configureShooter();
        configureIndexer();

        dashboardNotifier.startPeriodic(0.1);
    }

    private void configureShooter()
    {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        cfg.Slot0.kP = SHOOTER_kP;
        cfg.Slot0.kI = SHOOTER_kI;
        cfg.Slot0.kD = SHOOTER_kD;
        cfg.Slot0.kV = SHOOTER_kV;
        cfg.MotionMagic.MotionMagicAcceleration = SHOOTER_ACCELERATION;
        cfg.MotionMagic.MotionMagicJerk         = SHOOTER_JERK;
        cfg.Voltage.PeakForwardVoltage =  12;
        cfg.Voltage.PeakReverseVoltage = -12;

        shooterMotorRight.getConfigurator().apply(cfg);
        shooterMotorRight.setNeutralMode(NeutralModeValue.Coast);

        shooterMotorLeft.getConfigurator().apply(cfg);
        shooterMotorLeft.setNeutralMode(NeutralModeValue.Coast);
        shooterMotorLeft.setControl(new Follower(SHOOTER_RIGHT, MotorAlignmentValue.Opposed));
    }

    private void configureIndexer()
    {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        cfg.Voltage.PeakForwardVoltage =  12;
        cfg.Voltage.PeakReverseVoltage = -12;

        indexerMotorTop.getConfigurator().apply(cfg);
        indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);
    }

    // ── Helpers ───────────────────────────────────────────────────────────
    private double rpmToRps(double rpm) { return rpm / 60.0; }

    // ── Shooter public API ────────────────────────────────────────────────
    public void runShooter(double rpm)
    {
        targetShooterRPM = rpm;
        shooterMotorRight.setControl(shooterVelocityRequest.withVelocity(rpmToRps(rpm)));
    }

    public void runShooterDefault() { runShooter(SHOOTER_CRUISE_VELOCITY); }
    public void runShooterPass()    { runShooter(SHOOTER_PASS_SPEED); }

    public void stopShooter()
    {
        shooterMotorRight.setControl(coastOut);
        targetShooterRPM = 0;
    }

    public boolean shooterAtSpeed()
    {
        double currentRps = shooterVelocitySignal.getValueAsDouble();
        double targetRps  = rpmToRps(targetShooterRPM);
        return Math.abs(Math.abs(currentRps) - Math.abs(targetRps)) < 2.5;
    }

    public double getShooterRPM()
    {
        return shooterVelocitySignal.getValueAsDouble() * 60.0;
    }

    // ── Indexer public API ────────────────────────────────────────────────
    public void runIndexer(double rpm)
    {
        //indexerMotorTop.setControl(indexerVelocityRequest.withVelocity(rpmToRps(rpm)));
        indexerMotorTop.set(rpm);
    }

    public void stopIndexer()
    {
        //indexerMotorTop.setControl(coastOut);
        indexerMotorTop.set(0);
    }

    public double getIndexerRPM()
    {
        return indexerVelocitySignal.getValueAsDouble() * 60.0;
    }

    // ── Sensor ────────────────────────────────────────────────────────────
    public boolean getSensor() { return shooterBeamBreak.get(); }

    // ── Dashboard update — called by Notifier at 10 Hz ───────────────────
    private void updateDashboard()
    {
        SmartDashboard.putNumber("Shooter RPM",       getShooterRPM());
        SmartDashboard.putNumber("Shooter setpoint",       targetShooterRPM);

    }

    // ── Periodic ──────────────────────────────────────────────────────────
    @Override
    public void periodic()
    {
        // Refresh all CAN signals in one batch
        BaseStatusSignal.refreshAll(shooterVelocitySignal, indexerVelocitySignal);

        //updateShooterTuning();
        //updateIndexerTuning();
    }
}
