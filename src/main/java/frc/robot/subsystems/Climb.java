package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.*;

public class Climb extends SubsystemBase {

  private final TalonFX LeftClimbMotor =
      new TalonFX(climbConstants.ClimbMotorLeft, Constants.CANIVORE);

  private final TalonFX RightClimbMotor =
      new TalonFX(climbConstants.ClimbMotorRight, Constants.CANIVORE);

  private final CANdi candi = new CANdi(50, Constants.CANIVORE);

  private final MotionMagicVoltage motionMagicPosLeft = new MotionMagicVoltage(0);
  private final MotionMagicVoltage motionMagicPosRight = new MotionMagicVoltage(0);

  private double newTargetPositionRight = 0;
  private double newTargetPositionLeft = 0;

  private final StateMachine stateMachine;

  public Climb(StateMachine _stateMachine) {

    stateMachine = _stateMachine;

    /*
     * -----------------------------
     * LEFT MOTOR CONFIG
     * -----------------------------
     */

    TalonFXConfiguration LeftConfig = new TalonFXConfiguration();

    LeftConfig.Slot0.kP = climbConstants.LeftkP;
    LeftConfig.Slot0.kI = climbConstants.LeftkI;
    LeftConfig.Slot0.kD = climbConstants.LeftkD;

    LeftConfig.MotionMagic.MotionMagicCruiseVelocity =
        climbConstants.LeftCRUISE_VELOCITY;

    LeftConfig.MotionMagic.MotionMagicAcceleration =
        climbConstants.LeftACCELERATION;

    LeftClimbMotor.getConfigurator().apply(LeftConfig);
    LeftClimbMotor.setNeutralMode(NeutralModeValue.Brake);

    /*
     * -----------------------------
     * RIGHT MOTOR CONFIG
     * -----------------------------
     */

    TalonFXConfiguration RightConfig = new TalonFXConfiguration();

    RightConfig.Slot0.kP = climbConstants.RightkP;
    RightConfig.Slot0.kI = climbConstants.RightkI;
    RightConfig.Slot0.kD = climbConstants.RightkD;

    RightConfig.MotionMagic.MotionMagicCruiseVelocity =
        climbConstants.RightCRUISE_VELOCITY;

    RightConfig.MotionMagic.MotionMagicAcceleration =
        climbConstants.RightACCELERATION;

    RightClimbMotor.getConfigurator().apply(RightConfig);
    RightClimbMotor.setNeutralMode(NeutralModeValue.Brake);

    /*
     * -----------------------------
     * HARDWARE LIMIT SWITCHES
     * -----------------------------
     * S1 = Right bottom
     * S2 = Left bottom
     * Reverse limit = bottom
     */

    HardwareLimitSwitchConfigs leftLimit = new HardwareLimitSwitchConfigs();

    leftLimit.withReverseLimitRemoteCANdiS2(candi);
    leftLimit.ReverseLimitEnable = true;
    leftLimit.ReverseLimitAutosetPositionEnable = true;
    leftLimit.ReverseLimitAutosetPositionValue = 0;

    HardwareLimitSwitchConfigs rightLimit = new HardwareLimitSwitchConfigs();

    rightLimit.withReverseLimitRemoteCANdiS1(candi);
    rightLimit.ReverseLimitEnable = true;
    rightLimit.ReverseLimitAutosetPositionEnable = true;
    rightLimit.ReverseLimitAutosetPositionValue = 0;

    LeftClimbMotor.getConfigurator().apply(leftLimit);
    RightClimbMotor.getConfigurator().apply(rightLimit);

    System.out.println("Climb CANdi limit switches configured.");
  }

  /*
   * --------------------------------
   * LIMIT SWITCH STATUS
   * --------------------------------
   */

  public boolean LeftAtBottom() {
    StatusSignal<Boolean> sig = candi.getS2Closed();
    sig.refresh();
    return sig.getValue();
  }

  public boolean RightAtBottom() {
    StatusSignal<Boolean> sig = candi.getS1Closed();
    sig.refresh();
    return sig.getValue();
  }

  /*
   * --------------------------------
   * MOTION MAGIC HEIGHT CONTROL
   * --------------------------------
   */

  public void setRightHeight(double targetPos) {

    targetPos =
        MathUtil.clamp(
            targetPos,
            climbConstants.RightMIN_HEIGHT,
            climbConstants.RightMAX_HEIGHT);

    newTargetPositionRight = targetPos;

    RightClimbMotor.setControl(
        motionMagicPosRight
            .withPosition(newTargetPositionRight)
            .withSlot(0));
  }

  public void setLeftHeight(double targetPos) {

    targetPos =
        MathUtil.clamp(
            targetPos,
            climbConstants.LeftMIN_HEIGHT,
            climbConstants.LeftMAX_HEIGHT);

    newTargetPositionLeft = targetPos;

    LeftClimbMotor.setControl(
        motionMagicPosLeft
            .withPosition(newTargetPositionLeft)
            .withSlot(0));
  }

  /*
   * --------------------------------
   * MANUAL SPEED CONTROL
   * --------------------------------
   */

  public void setRightSpeed(double speed) {
    RightClimbMotor.set(speed);
  }

  public void setLeftSpeed(double speed) {
    LeftClimbMotor.set(speed);
  }

  /*
   * --------------------------------
   * POSITION ACCESS
   * --------------------------------
   */

  public double getCurrentRightPosition() {
    return RightClimbMotor.getPosition().getValueAsDouble();
  }

  public double getCurrentLeftPosition() {
    return LeftClimbMotor.getPosition().getValueAsDouble();
  }

  /*
   * --------------------------------
   * STOP
   * --------------------------------
   */

  public void stop() {
    LeftClimbMotor.stopMotor();
    RightClimbMotor.stopMotor();
  }

  /*
   * --------------------------------
   * SETPOINT CHECK
   * --------------------------------
   */

  public boolean LeftAtSetpoint() {

    return Math.abs(
            LeftClimbMotor.getPosition().getValueAsDouble()
                - newTargetPositionLeft)
        < 0.1;
  }

  public boolean RightAtSetpoint() {

    return Math.abs(
            RightClimbMotor.getPosition().getValueAsDouble()
                - newTargetPositionRight)
        < 0.1;
  }

  public boolean atSetpoint() {
    return LeftAtSetpoint() && RightAtSetpoint();
  }

  /*
   * --------------------------------
   * DESYNC PROTECTION
   * --------------------------------
   */

  private void syncProtection() {

    double diff =
        Math.abs(
            LeftClimbMotor.getPosition().getValueAsDouble()
                - RightClimbMotor.getPosition().getValueAsDouble());

    if (diff > 1.0) {

      stop();

      DriverStation.reportWarning(
          "CLIMB DESYNC DETECTED", false);
    }
  }

  /*
   * --------------------------------
   * PERIODIC
   * --------------------------------
   */

  @Override
  public void periodic() {

    syncProtection();

    SmartDashboard.putNumber(
        "Right Climb Set", newTargetPositionRight);

    SmartDashboard.putNumber(
        "Right Climb Pos", getCurrentRightPosition());

    SmartDashboard.putNumber(
        "Left Climb Set", newTargetPositionLeft);

    SmartDashboard.putNumber(
        "Left Climb Pos", getCurrentLeftPosition());

    SmartDashboard.putBoolean(
        "Left Climb Limit", LeftAtBottom());

    SmartDashboard.putBoolean(
        "Right Climb Limit", RightAtBottom());
  }

  @Override
  public void simulationPeriodic() {}
}