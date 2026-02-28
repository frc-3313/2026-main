package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.constants.*;;

public class Shooter extends SubsystemBase {

    private final TalonFX shooterMotor = new TalonFX(shooterConstants.ShooterRight);
    private final TalonFX shooterMotorTwo = new TalonFX(shooterConstants.ShooterLeft);
    private final TalonFX indexerMotorTop = new TalonFX(shooterConstants.IndexerTop);

    private final VelocityVoltage shooterVelocity = new VelocityVoltage(0);
    private final VelocityVoltage indexerVelocity = new VelocityVoltage(0);

    private double targetRPM = 0;
    private double targetIndexerRPM = 0;
    private final DigitalInput ShooterBeamBreak = new DigitalInput(2);

    public Shooter() {

        // Shooter config
        TalonFXConfiguration shooterCfg = new TalonFXConfiguration();
        shooterCfg.Slot0.kP = shooterConstants.ShooterkP;
        shooterCfg.Slot0.kI = shooterConstants.ShooterkI;
        shooterCfg.Slot0.kD = shooterConstants.ShooterkD;

        shooterCfg.Voltage.PeakForwardVoltage = 12;
        shooterCfg.Voltage.PeakReverseVoltage = -12;

        shooterMotor.getConfigurator().apply(shooterCfg);
        shooterMotor.setNeutralMode(NeutralModeValue.Coast);

        shooterMotorTwo.getConfigurator().apply(shooterCfg);
        shooterMotorTwo.setNeutralMode(NeutralModeValue.Coast);

        // Follower MUST be Opposed for your setup
        shooterMotorTwo.setControl(new Follower(shooterConstants.ShooterLeft, MotorAlignmentValue.Opposed));

        // Indexer config
        TalonFXConfiguration indexerCfg = new TalonFXConfiguration();
        indexerCfg.Slot0.kP = shooterConstants.IndexerTopkP;
        indexerCfg.Slot0.kI = shooterConstants.IndexerTopkI;
        indexerCfg.Slot0.kD = shooterConstants.IndexerTopkD;

        indexerCfg.Voltage.PeakForwardVoltage = 12;
        indexerCfg.Voltage.PeakReverseVoltage = -12;

        indexerMotorTop.getConfigurator().apply(indexerCfg);
        indexerMotorTop.setNeutralMode(NeutralModeValue.Brake);

        // Dashboard tuning entries
        // SmartDashboard.putNumber("Shooter kP", shooterCfg.Slot0.kP);
        // SmartDashboard.putNumber("Shooter kI", shooterCfg.Slot0.kI);
        // SmartDashboard.putNumber("Shooter kD", shooterCfg.Slot0.kD);
        // SmartDashboard.putNumber("Shooter Target RPM", 0);

        // SmartDashboard.putNumber("Indexer kP", indexerCfg.Slot0.kP);
        // SmartDashboard.putNumber("Indexer kI", indexerCfg.Slot0.kI);
        // SmartDashboard.putNumber("Indexer kD", indexerCfg.Slot0.kD);
        // SmartDashboard.putNumber("Indexer Target RPM", 0);
    }

    private double rpmToRps(double rpm) {
        return rpm / 60.0;
    }

    // SHOOTER CONTROL
    public void runShooter(double rpm) {
        targetRPM = rpm;
        shooterMotor.set(-1);
    }

    public void stopShooter() {
        shooterMotor.set(0);
        targetRPM = 0;
    }

    public boolean shooterAtSpeed() {
        return Math.abs(shooterMotor.getVelocity().getValueAsDouble() - rpmToRps(targetRPM/60)) < (5.0);
    }
    public boolean Sensor(){
  return ShooterBeamBreak.get();
}
    // INDEXER CONTROL
    public void runIndexer(double rpm) {
        targetIndexerRPM = rpm;
        indexerMotorTop.set(rpm);
    }

    public void stopIndexer() {
      indexerMotorTop.set(0);
        targetIndexerRPM = 0;
    }

    public double getShooterSpeed()
    {
        return shooterMotor.getVelocity().getValueAsDouble() * 60.0;
    }
    @Override
    public void periodic() {

        // // SHOOTER PID TUNING
        // double newSP = SmartDashboard.getNumber("Shooter kP", 0);
        // double newSI = SmartDashboard.getNumber("Shooter kI", 0);
        // double newSD = SmartDashboard.getNumber("Shooter kD", 0);

        // TalonFXConfiguration shooterCfg = new TalonFXConfiguration();
        // shooterMotor.getConfigurator().refresh(shooterCfg);

        // if (shooterCfg.Slot0.kP != newSP || shooterCfg.Slot0.kI != newSI || shooterCfg.Slot0.kD != newSD) {
        //     shooterCfg.Slot0.kP = newSP;
        //     shooterCfg.Slot0.kI = newSI;
        //     shooterCfg.Slot0.kD = newSD;
        //     shooterMotor.getConfigurator().apply(shooterCfg);
        // }

        // // INDEXER PID TUNING
        // double newIP = SmartDashboard.getNumber("Indexer kP", 0);
        // double newII = SmartDashboard.getNumber("Indexer kI", 0);
        // double newID = SmartDashboard.getNumber("Indexer kD", 0);

        // TalonFXConfiguration indexerCfg = new TalonFXConfiguration();
        // indexerMotorTop.getConfigurator().refresh(indexerCfg);

        // if (indexerCfg.Slot0.kP != newIP || indexerCfg.Slot0.kI != newII || indexerCfg.Slot0.kD != newID) {
        //     indexerCfg.Slot0.kP = newIP;
        //     indexerCfg.Slot0.kI = newII;
        //     indexerCfg.Slot0.kD = newID;
        //     indexerMotorTop.getConfigurator().apply(indexerCfg);
        // }

        // DASHBOARD READOUTS
        SmartDashboard.putNumber("Shooter RPM", shooterMotor.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putNumber("shooter set", targetRPM);
        SmartDashboard.putNumber("Indexer RPM", indexerMotorTop.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putBoolean("shooter seneor", ShooterBeamBreak.get());
    }

}
