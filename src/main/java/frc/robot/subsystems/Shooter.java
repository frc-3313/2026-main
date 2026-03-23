// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Shooter extends SubsystemBase {

    // ── Constants (inlined from shooterConstants.java) ────────────────────
    // Motor IDs
    private static final int    SHOOTER_LEFT              = 31;
    private static final int    SHOOTER_RIGHT             = 32;
    private static final int    INDEXER_TOP               = 34;

    // Shooter PID & Motion Magic
    private static final double SHOOTER_kP                = 0.7;
    private static final double SHOOTER_kI                = 0.0;
    private static final double SHOOTER_kD                = 0.0;
    private static final double SHOOTER_kV                = 0.113;
    private static final double SHOOTER_ACCELERATION      = 800.0;
    private static final double SHOOTER_JERK              = 0.0;

    // Shooter speeds (RPM — negative = shooter direction)
    private static final double SHOOTER_CRUISE_VELOCITY   = -4000.0;
    private static final double SHOOTER_PASS_SPEED        = -3000.0;

    // Indexer PID & Motion Magic
    // NOTE: kV was missing from original constants — set to 0.12 as a starting point, tune on robot
    private static final double INDEXER_kP                = 4.8;
    private static final double INDEXER_kI                = 0.00001;
    private static final double INDEXER_kD                = 0.1;
    private static final double INDEXER_kV                = 0.12;   // ← tune me
    // NOTE: Accel/Jerk were placeholder 1s in original constants — set reasonable starting values
    private static final double INDEXER_ACCELERATION      = 200.0;  // ← tune me
    private static final double INDEXER_JERK              = 2000.0; // ← tune me (0 = disabled)

    // ── Hardware ──────────────────────────────────────────────────────────
    private final TalonFX shooterMotorRight = new TalonFX(SHOOTER_RIGHT, CANBus.roboRIO());
    private final TalonFX shooterMotorLeft  = new TalonFX(SHOOTER_LEFT,  CANBus.roboRIO());
    private final TalonFX indexerMotorTop   = new TalonFX(INDEXER_TOP,   CANBus.roboRIO());

    private final DigitalInput shooterBeamBreak = new DigitalInput(2);

    // ── Control requests ──────────────────────────────────────────────────
    private final MotionMagicVelocityVoltage shooterVelocityRequest =
        new MotionMagicVelocityVoltage(0).withSlot(0);
    private final MotionMagicVelocityVoltage indexerVelocityRequest =
        new MotionMagicVelocityVoltage(0).withSlot(0);
    private final CoastOut coastOut = new CoastOut();

    // ── State ─────────────────────────────────────────────────────────────
    private double targetShooterRPM = 0;

    // Shooter tuning shadow values
    private double lastShooterKP    = SHOOTER_kP;
    private double lastShooterKI    = SHOOTER_kI;
    private double lastShooterKD    = SHOOTER_kD;
    private double lastShooterKV    = SHOOTER_kV;
    private double lastShooterAccel = SHOOTER_ACCELERATION;
    private double lastShooterJerk  = SHOOTER_JERK;

    // Indexer tuning shadow values
    private double lastIndexerKP    = INDEXER_kP;
    private double lastIndexerKI    = INDEXER_kI;
    private double lastIndexerKD    = INDEXER_kD;
    private double lastIndexerKV    = INDEXER_kV;
    private double lastIndexerAccel = INDEXER_ACCELERATION;
    private double lastIndexerJerk  = INDEXER_JERK;

    // ── Constructor ───────────────────────────────────────────────────────
    public Shooter()
    {
        configureShooter();
        configureIndexer();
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

        SmartDashboard.putNumber("Shooter/kP",    SHOOTER_kP);
        SmartDashboard.putNumber("Shooter/kI",    SHOOTER_kI);
        SmartDashboard.putNumber("Shooter/kD",    SHOOTER_kD);
        SmartDashboard.putNumber("Shooter/kV",    SHOOTER_kV);
        SmartDashboard.putNumber("Shooter/Accel", SHOOTER_ACCELERATION);
        SmartDashboard.putNumber("Shooter/Jerk",  SHOOTER_JERK);
    }

    private void configureIndexer()
    {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        cfg.Slot0.kP = INDEXER_kP;
        cfg.Slot0.kI = INDEXER_kI;
        cfg.Slot0.kD = INDEXER_kD;
        cfg.Slot0.kV = INDEXER_kV;
        cfg.MotionMagic.MotionMagicAcceleration = INDEXER_ACCELERATION;
        cfg.MotionMagic.MotionMagicJerk         = INDEXER_JERK;
        cfg.Voltage.PeakForwardVoltage =  12;
        cfg.Voltage.PeakReverseVoltage = -12;

        indexerMotorTop.getConfigurator().apply(cfg);
        indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);

        SmartDashboard.putNumber("Indexer/kP",    INDEXER_kP);
        SmartDashboard.putNumber("Indexer/kI",    INDEXER_kI);
        SmartDashboard.putNumber("Indexer/kD",    INDEXER_kD);
        SmartDashboard.putNumber("Indexer/kV",    INDEXER_kV);
        SmartDashboard.putNumber("Indexer/Accel", INDEXER_ACCELERATION);
        SmartDashboard.putNumber("Indexer/Jerk",  INDEXER_JERK);
    }

    // ── Helpers ───────────────────────────────────────────────────────────
    private double rpmToRps(double rpm) { return rpm / 60.0; }

    // ── Shooter public API ────────────────────────────────────────────────

    /** Run shooter wheels at the given RPM (use negative values per CRUISE_VELOCITY convention). */
    public void runShooter(double rpm)
    {
        targetShooterRPM = rpm;
        shooterMotorRight.setControl(shooterVelocityRequest.withVelocity(rpmToRps(rpm)));
    }

    /** Convenience: run at the default cruise/shoot speed. */
    public void runShooterDefault() { runShooter(SHOOTER_CRUISE_VELOCITY); }

    /** Convenience: run at pass speed. */
    public void runShooterPass() { runShooter(SHOOTER_PASS_SPEED); }

    public void stopShooter()
    {
        shooterMotorRight.setControl(coastOut);
        targetShooterRPM = 0;
    }

    public boolean shooterAtSpeed()
    {
        double currentRps = shooterMotorRight.getVelocity().getValueAsDouble();
        double targetRps  = rpmToRps(targetShooterRPM);
        return Math.abs(Math.abs(currentRps) - Math.abs(targetRps)) < 2.5;
    }

    public double getShooterRPM()
    {
        return shooterMotorRight.getVelocity().getValueAsDouble() * 60.0;
    }

    // ── Indexer public API ────────────────────────────────────────────────

    /** Run indexer at the given RPM using closed-loop MotionMagic velocity control. */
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
        return indexerMotorTop.getVelocity().getValueAsDouble() * 60.0;
    }

    // ── Sensor ────────────────────────────────────────────────────────────
    public boolean getSensor() { return shooterBeamBreak.get(); }

    // ── Tuning ────────────────────────────────────────────────────────────
    private void updateShooterTuning()
    {
        double kP    = SmartDashboard.getNumber("Shooter/kP",    lastShooterKP);
        double kI    = SmartDashboard.getNumber("Shooter/kI",    lastShooterKI);
        double kD    = SmartDashboard.getNumber("Shooter/kD",    lastShooterKD);
        double kV    = SmartDashboard.getNumber("Shooter/kV",    lastShooterKV);
        double accel = SmartDashboard.getNumber("Shooter/Accel", lastShooterAccel);
        double jerk  = SmartDashboard.getNumber("Shooter/Jerk",  lastShooterJerk);

        if (kP != lastShooterKP || kI != lastShooterKI || kD != lastShooterKD ||
            kV != lastShooterKV || accel != lastShooterAccel || jerk != lastShooterJerk)
        {
            TalonFXConfiguration cfg = new TalonFXConfiguration();
            cfg.Slot0.kP = kP;  cfg.Slot0.kI = kI;
            cfg.Slot0.kD = kD;  cfg.Slot0.kV = kV;
            cfg.MotionMagic.MotionMagicAcceleration = accel;
            cfg.MotionMagic.MotionMagicJerk         = jerk;
            cfg.Voltage.PeakForwardVoltage =  12;
            cfg.Voltage.PeakReverseVoltage = -12;

            shooterMotorRight.getConfigurator().apply(cfg);
            shooterMotorLeft.getConfigurator().apply(cfg);
            // Re-assert follower — applying a full config resets control mode
            shooterMotorLeft.setControl(new Follower(SHOOTER_RIGHT, MotorAlignmentValue.Opposed));

            lastShooterKP = kP;  lastShooterKI = kI;
            lastShooterKD = kD;  lastShooterKV = kV;
            lastShooterAccel = accel;  lastShooterJerk = jerk;
        }
    }

    private void updateIndexerTuning()
    {
        double kP    = SmartDashboard.getNumber("Indexer/kP",    lastIndexerKP);
        double kI    = SmartDashboard.getNumber("Indexer/kI",    lastIndexerKI);
        double kD    = SmartDashboard.getNumber("Indexer/kD",    lastIndexerKD);
        double kV    = SmartDashboard.getNumber("Indexer/kV",    lastIndexerKV);
        double accel = SmartDashboard.getNumber("Indexer/Accel", lastIndexerAccel);
        double jerk  = SmartDashboard.getNumber("Indexer/Jerk",  lastIndexerJerk);

        if (kP != lastIndexerKP || kI != lastIndexerKI || kD != lastIndexerKD ||
            kV != lastIndexerKV || accel != lastIndexerAccel || jerk != lastIndexerJerk)
        {
            TalonFXConfiguration cfg = new TalonFXConfiguration();
            cfg.Slot0.kP = kP;  cfg.Slot0.kI = kI;
            cfg.Slot0.kD = kD;  cfg.Slot0.kV = kV;
            cfg.MotionMagic.MotionMagicAcceleration = accel;
            cfg.MotionMagic.MotionMagicJerk         = jerk;
            cfg.Voltage.PeakForwardVoltage =  12;
            cfg.Voltage.PeakReverseVoltage = -12;

            indexerMotorTop.getConfigurator().apply(cfg);

            lastIndexerKP = kP;  lastIndexerKI = kI;
            lastIndexerKD = kD;  lastIndexerKV = kV;
            lastIndexerAccel = accel;  lastIndexerJerk = jerk;
        }
    }

    // ── Periodic ──────────────────────────────────────────────────────────
    @Override
    public void periodic()
    {
        updateShooterTuning();
        updateIndexerTuning();

        SmartDashboard.putNumber("Shooter RPM",     getShooterRPM());
        SmartDashboard.putNumber("Shooter Target",  targetShooterRPM);
        SmartDashboard.putBoolean("Shooter At Speed", shooterAtSpeed());
        SmartDashboard.putNumber("Indexer RPM",     getIndexerRPM());
        SmartDashboard.putBoolean("Shooter Sensor", shooterBeamBreak.get());
    }
}