package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Shooter extends SubsystemBase {

    private final TalonFX shooterMotorRight = new TalonFX(shooterConstants.ShooterRight, CANBus.roboRIO());
    private final TalonFX shooterMotorLeft  = new TalonFX(shooterConstants.ShooterLeft,  CANBus.roboRIO());
    private final TalonFX indexerMotorTop   = new TalonFX(shooterConstants.IndexerTop,   CANBus.roboRIO());

    private final MotionMagicVelocityVoltage motionMagicVelocity =
        new MotionMagicVelocityVoltage(0).withSlot(0);

    private final CoastOut coastOut = new CoastOut();

    private double targetRPM = 0;
    private final DigitalInput shooterBeamBreak = new DigitalInput(2);

    // ── Tuning shadow values — track what's currently applied ─────────────
    private double lastKP    = shooterConstants.ShooterkP;
    private double lastKI    = shooterConstants.ShooterkI;
    private double lastKD    = shooterConstants.ShooterkD;
    private double lastKV    = shooterConstants.ShooterkV;
    private double lastAccel = shooterConstants.ShooterACCELERATION;
    private double lastJerk  = shooterConstants.SHOOTER_JERK;

    public Shooter()
    {
        // ── Shooter config ────────────────────────────────────────────────
        TalonFXConfiguration shooterCfg = new TalonFXConfiguration();
        shooterCfg.Slot0.kP = shooterConstants.ShooterkP;
        shooterCfg.Slot0.kI = shooterConstants.ShooterkI;
        shooterCfg.Slot0.kD = shooterConstants.ShooterkD;
        shooterCfg.Slot0.kV = shooterConstants.ShooterkV;
        shooterCfg.MotionMagic.MotionMagicAcceleration = shooterConstants.ShooterACCELERATION;
        shooterCfg.MotionMagic.MotionMagicJerk         = shooterConstants.SHOOTER_JERK;
        shooterCfg.Voltage.PeakForwardVoltage =  12;
        shooterCfg.Voltage.PeakReverseVoltage = -12;

        shooterMotorRight.getConfigurator().apply(shooterCfg);
        shooterMotorRight.setNeutralMode(NeutralModeValue.Coast);

        shooterMotorLeft.getConfigurator().apply(shooterCfg);
        shooterMotorLeft.setNeutralMode(NeutralModeValue.Coast);

        shooterMotorLeft.setControl(
            new Follower(shooterConstants.ShooterRight, MotorAlignmentValue.Opposed)
        );

        // ── Indexer config ────────────────────────────────────────────────
        TalonFXConfiguration indexerCfg = new TalonFXConfiguration();
        indexerCfg.Slot0.kP = shooterConstants.IndexerTopkP;
        indexerCfg.Slot0.kI = shooterConstants.IndexerTopkI;
        indexerCfg.Slot0.kD = shooterConstants.IndexerTopkD;
        indexerCfg.Voltage.PeakForwardVoltage =  12;
        indexerCfg.Voltage.PeakReverseVoltage = -12;

        indexerMotorTop.getConfigurator().apply(indexerCfg);
        indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);

        // ── Push initial tuning values to SmartDashboard ──────────────────
        // These populate the fields on first boot so you never start from blank
        SmartDashboard.putNumber("Shooter/kP",    shooterConstants.ShooterkP);
        SmartDashboard.putNumber("Shooter/kI",    shooterConstants.ShooterkI);
        SmartDashboard.putNumber("Shooter/kD",    shooterConstants.ShooterkD);
        SmartDashboard.putNumber("Shooter/kV",    shooterConstants.ShooterkV);
        SmartDashboard.putNumber("Shooter/Accel", shooterConstants.ShooterACCELERATION);
        SmartDashboard.putNumber("Shooter/Jerk",  shooterConstants.SHOOTER_JERK);
    }

    // ── Helpers ───────────────────────────────────────────────────────────

    private double rpmToRps(double rpm)
    {
        return rpm / 60.0;
    }

    // ── Tuning ────────────────────────────────────────────────────────────

    /**
     * Reads PID/Motion Magic values from SmartDashboard each loop.
     * Only reapplies the TalonFX config if at least one value has changed,
     * avoiding unnecessary CAN traffic every 20ms.
     */
    private void updateTuningFromDashboard()
    {
        double kP    = SmartDashboard.getNumber("Shooter/kP",    lastKP);
        double kI    = SmartDashboard.getNumber("Shooter/kI",    lastKI);
        double kD    = SmartDashboard.getNumber("Shooter/kD",    lastKD);
        double kV    = SmartDashboard.getNumber("Shooter/kV",    lastKV);
        double accel = SmartDashboard.getNumber("Shooter/Accel", lastAccel);
        double jerk  = SmartDashboard.getNumber("Shooter/Jerk",  lastJerk);

        boolean changed = kP    != lastKP
                       || kI    != lastKI
                       || kD    != lastKD
                       || kV    != lastKV
                       || accel != lastAccel
                       || jerk  != lastJerk;

        if (changed)
        {
            TalonFXConfiguration shooterCfg = new TalonFXConfiguration();
            shooterCfg.Slot0.kP = kP;
            shooterCfg.Slot0.kI = kI;
            shooterCfg.Slot0.kD = kD;
            shooterCfg.Slot0.kV = kV;
            shooterCfg.MotionMagic.MotionMagicAcceleration = accel;
            shooterCfg.MotionMagic.MotionMagicJerk         = jerk;
            shooterCfg.Voltage.PeakForwardVoltage =  12;
            shooterCfg.Voltage.PeakReverseVoltage = -12;

            shooterMotorRight.getConfigurator().apply(shooterCfg);
            shooterMotorLeft.getConfigurator().apply(shooterCfg);

            // Re-set follower since applying a full config resets control mode
            shooterMotorLeft.setControl(
                new Follower(shooterConstants.ShooterRight, MotorAlignmentValue.Opposed)
            );

            lastKP    = kP;
            lastKI    = kI;
            lastKD    = kD;
            lastKV    = kV;
            lastAccel = accel;
            lastJerk  = jerk;
        }
    }

    // ── Shooter control ───────────────────────────────────────────────────

    public void runShooter(double rpm)
    {
        targetRPM = rpm;
        shooterMotorRight.setControl(
            motionMagicVelocity.withVelocity(rpmToRps(rpm))
        );
    }

    public void stopShooter()
    {
        shooterMotorRight.setControl(coastOut);
        targetRPM = 0;
    }

    public boolean shooterAtSpeed()
    {
        double currentRps = shooterMotorRight.getVelocity().getValueAsDouble();
        double targetRps  = rpmToRps(targetRPM);
        return Math.abs(Math.abs(currentRps) - Math.abs(targetRps)) < 2.5;
    }

    public boolean getSensor()
    {
        return shooterBeamBreak.get();
    }

    public double getShooterRPM()
    {
        return shooterMotorRight.getVelocity().getValueAsDouble() * 60.0;
    }

    // ── Indexer control ───────────────────────────────────────────────────

    public void runIndexer(double speed)
    {
        indexerMotorTop.set(speed);
    }

    public void stopIndexer()
    {
        indexerMotorTop.set(0);
    }

    // ── Periodic ──────────────────────────────────────────────────────────

    @Override
    public void periodic()
    {
        updateTuningFromDashboard();

        SmartDashboard.putNumber("Shooter RPM",     getShooterRPM());
        SmartDashboard.putNumber("Shooter Target",  targetRPM);
        SmartDashboard.putNumber("Indexer RPM",     indexerMotorTop.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putBoolean("Shooter Sensor", shooterBeamBreak.get());
    }
}