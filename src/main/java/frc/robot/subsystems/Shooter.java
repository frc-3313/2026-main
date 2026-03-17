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

    private final TalonFX shooterMotorRight    = new TalonFX(shooterConstants.ShooterRight,CANBus.roboRIO());
    private final TalonFX shooterMotorLeft = new TalonFX(shooterConstants.ShooterLeft, CANBus.roboRIO());
    private final TalonFX indexerMotorTop = new TalonFX(shooterConstants.IndexerTop, CANBus.roboRIO());

    // MotionMagicVelocityVoltage — velocity in RPS, not RPM
    private final MotionMagicVelocityVoltage motionMagicVelocity =
        new MotionMagicVelocityVoltage(0).withSlot(0);

    // CoastOut lets the shooter wheels spin down naturally — no active braking
    private final CoastOut coastOut = new CoastOut();

    private double targetRPM = 0;
    private final DigitalInput shooterBeamBreak = new DigitalInput(2);

    public Shooter()
    {
        // ── Shooter config ────────────────────────────────────────────────
        TalonFXConfiguration shooterCfg = new TalonFXConfiguration();

        // PID — kP/kI/kD are from your constants; add kV (feedforward) for velocity control
        // kV = 12V / (max RPS).  For a Kraken spinning ~100 RPS free, kV ≈ 0.12
        // Tune kV first so the wheel reaches speed, then use kP to clean up error.
        shooterCfg.Slot0.kP = shooterConstants.ShooterkP;
        shooterCfg.Slot0.kI = shooterConstants.ShooterkI;
        shooterCfg.Slot0.kD = shooterConstants.ShooterkD;
        shooterCfg.Slot0.kV = shooterConstants.ShooterkV; 

        // Motion Magic Velocity profile
        // Acceleration: how fast to ramp up to target RPS (RPS per second)
        // Jerk: smooths the acceleration ramp (RPS per second²), 0 = disabled
        shooterCfg.MotionMagic.MotionMagicAcceleration = shooterConstants.ShooterACCELERATION;
        shooterCfg.MotionMagic.MotionMagicJerk         = shooterConstants.SHOOTER_JERK;

        shooterCfg.Voltage.PeakForwardVoltage =  12;
        shooterCfg.Voltage.PeakReverseVoltage = -12;

        shooterMotorRight.getConfigurator().apply(shooterCfg);
        shooterMotorRight.setNeutralMode(NeutralModeValue.Coast);

        shooterMotorLeft.getConfigurator().apply(shooterCfg);
        shooterMotorLeft.setNeutralMode(NeutralModeValue.Coast);

        // Follower — opposed so the two wheels spin in opposite directions correctly
        shooterMotorLeft.setControl(
            new Follower(shooterConstants.ShooterRight, MotorAlignmentValue.Opposed)
        );
        // NOTE: changed follower master to ShooterRight (masterMotor) — was ShooterLeft before,
        // which made the follower follow itself. Double-check this matches your wiring.

        // ── Indexer config ────────────────────────────────────────────────
        TalonFXConfiguration indexerCfg = new TalonFXConfiguration();
        indexerCfg.Slot0.kP = shooterConstants.IndexerTopkP;
        indexerCfg.Slot0.kI = shooterConstants.IndexerTopkI;
        indexerCfg.Slot0.kD = shooterConstants.IndexerTopkD;

        indexerCfg.Voltage.PeakForwardVoltage =  12;
        indexerCfg.Voltage.PeakReverseVoltage = -12;

        indexerMotorTop.getConfigurator().apply(indexerCfg);
        indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);
    }

    // ── Helpers ───────────────────────────────────────────────────────────

    /** Converts RPM → RPS (what CTRE expects for velocity) */
    private double rpmToRps(double rpm)
    {
        return rpm / 60.0;
    }

    // ── Shooter control ───────────────────────────────────────────────────

    /**
     * Spin the shooter wheels to a target RPM using Motion Magic Velocity.
     * The profile ramps up smoothly using the configured acceleration/jerk.
     */
    public void runShooter(double rpm)
    {
        targetRPM = rpm;
        // Negate RPS because your original code used set(-1) — adjust sign if needed
        shooterMotorRight.setControl(
            motionMagicVelocity.withVelocity(rpmToRps(rpm))
        );
    }

    /**
     * Release the shooter wheels to coast freely to 0.
     * CoastOut removes all active control — wheels spin down on their own.
     */
    public void stopShooter()
    {
        shooterMotorRight.setControl(coastOut);
        targetRPM = 0;
    }

    /**
     * Returns true when the shooter is within 150 RPM of the target.
     * Adjust the tolerance (2.5 RPS) to your preference.
     */
    public boolean shooterAtSpeed()
    {
        double currentRps = shooterMotorRight.getVelocity().getValueAsDouble();
        double targetRps  = rpmToRps(targetRPM);
        return Math.abs(Math.abs(currentRps) - Math.abs(targetRps)) < 2.5; // 2.5 RPS = 150 RPM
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
        SmartDashboard.putNumber("Shooter RPM",    getShooterRPM());
        SmartDashboard.putNumber("Shooter Target", targetRPM);
        SmartDashboard.putNumber("Indexer RPM",    indexerMotorTop.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putBoolean("Shooter Sensor", shooterBeamBreak.get());
    }
}