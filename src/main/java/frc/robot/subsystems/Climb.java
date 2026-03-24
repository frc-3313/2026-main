package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.*;

public class Climb extends SubsystemBase {

    private final TalonFX LeftClimbMotor =
        new TalonFX(climbConstants.ClimbMotorLeft, Constants.CANIVORE);

    private final CANdi candi = new CANdi(50, Constants.CANIVORE);

    private final MotionMagicVoltage motionMagicPosLeft = new MotionMagicVoltage(0);

    private double newTargetPositionLeft = 0;

    // ── Cached signals — avoids blocking CAN reads in periodic/methods ────
    private final StatusSignal<Angle>   leftPositionSignal = LeftClimbMotor.getPosition();
    private final StatusSignal<Boolean> s2Signal           = candi.getS2Closed();

    // ── Dashboard Notifier — 10 Hz instead of 50 Hz ───────────────────────
    private final Notifier dashboardNotifier = new Notifier(this::updateDashboard);

    public Climb() {

        TalonFXConfiguration LeftConfig = new TalonFXConfiguration();
        LeftConfig.Slot0.kP = climbConstants.LeftkP;
        LeftConfig.Slot0.kI = climbConstants.LeftkI;
        LeftConfig.Slot0.kD = climbConstants.LeftkD;
        LeftConfig.MotionMagic.MotionMagicCruiseVelocity = climbConstants.LeftCRUISE_VELOCITY;
        LeftConfig.MotionMagic.MotionMagicAcceleration   = climbConstants.LeftACCELERATION;

        LeftClimbMotor.getConfigurator().apply(LeftConfig);
        LeftClimbMotor.setNeutralMode(NeutralModeValue.Brake);

        HardwareLimitSwitchConfigs leftLimit = new HardwareLimitSwitchConfigs();
        leftLimit.withReverseLimitRemoteCANdiS2(candi);
        leftLimit.ReverseLimitEnable                    = true;
        leftLimit.ReverseLimitAutosetPositionEnable     = true;
        leftLimit.ReverseLimitAutosetPositionValue      = 0;
        LeftClimbMotor.getConfigurator().apply(leftLimit);

        System.out.println("Climb CANdi limit switches configured.");

        dashboardNotifier.startPeriodic(0.1);
    }

    // ── Limit switch — reads cached signal, no blocking CAN call ─────────
    public boolean LeftAtBottom() {
        return s2Signal.getValue();
    }

    public void setLeftHeight(double targetPos) {
        targetPos = MathUtil.clamp(targetPos, climbConstants.LeftMIN_HEIGHT, climbConstants.LeftMAX_HEIGHT);
        newTargetPositionLeft = targetPos;
        LeftClimbMotor.setControl(motionMagicPosLeft.withPosition(newTargetPositionLeft).withSlot(0));
    }

    public void setLeftSpeed(double speed) {
        LeftClimbMotor.set(speed);
    }

    public double getCurrentLeftPosition() {
        return leftPositionSignal.getValueAsDouble();
    }

    public void stop() {
        LeftClimbMotor.stopMotor();
    }

    public boolean LeftAtSetpoint() {
        return Math.abs(leftPositionSignal.getValueAsDouble() - newTargetPositionLeft) < 0.1;
    }

    // ── Dashboard update — called by Notifier at 10 Hz ───────────────────
    private void updateDashboard() {
        SmartDashboard.putNumber("Left Climb Set",   newTargetPositionLeft);
        SmartDashboard.putNumber("Left Climb Pos",   getCurrentLeftPosition());
        SmartDashboard.putBoolean("Left Climb Limit", LeftAtBottom());
    }

    @Override
    public void periodic() {
        // Refresh all CAN signals in one batch — no blocking reads anywhere
        BaseStatusSignal.refreshAll(leftPositionSignal, s2Signal);
    }

    @Override
    public void simulationPeriodic() {}
}
