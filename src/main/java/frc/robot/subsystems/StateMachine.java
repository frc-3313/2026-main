// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Helpers.HubActive;
import frc.robot.constants.Constants.CandleConstants;
import frc.robot.generated.TunerConstants;

public class StateMachine extends SubsystemBase
{
    private double distanceToHub = 0;
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private CANdleSystem candleSystem;
    private Translation2d hubPosition;
    private Translation2d toHub;

    // ── HubActive helper ──────────────────────────────────────────────────
    private final HubActive hubActive = new HubActive();

    // ── State cache — only send CAN updates when state actually changes ───
    private int lastShift = -1; // -1 forces a write on first loop
    public String gameData;
    public void setDistanceToHub(double input) { distanceToHub = input; }
    public double getDistanceToHub()           { return distanceToHub; }
    public double getMaxSpeed()                { return MaxSpeed; }
    public Translation2d getHubPosition()      { return hubPosition; }
    public Translation2d getToHub()            { return toHub; }
    public void setHubPosition(Translation2d position) { hubPosition = position; }
    public void setToHub(Translation2d toHub) { this.toHub = toHub; }
    
    public StateMachine(CANdleSystem caNdleSystem)
    {
        this.candleSystem = caNdleSystem;
    }

    @Override
    public void periodic()
    {
          if(gameData == null)
                gameData = DriverStation.getGameSpecificMessage();
        int shift1Active = hubActive.isHubActive(gameData);

        // Skip CAN writes entirely if nothing changed
        if (shift1Active == lastShift) return;

        lastShift = shift1Active;

        if (shift1Active == 1)
        {
            candleSystem.setColor(CandleConstants.green,  CandleConstants.ONBOARD_START, CandleConstants.ONBOARD_END);
            candleSystem.setColor(CandleConstants.green,  CandleConstants.STRIP_START,   CandleConstants.STRIP_END);
        }
        else if (shift1Active == 2)
        {
            candleSystem.setColor(CandleConstants.yellow, CandleConstants.ONBOARD_START, CandleConstants.ONBOARD_END);
            candleSystem.setColor(CandleConstants.yellow, CandleConstants.STRIP_START,   CandleConstants.STRIP_END);
        }
        else if (shift1Active == 3)
        {
            candleSystem.setColor(CandleConstants.purple,    CandleConstants.ONBOARD_START, CandleConstants.ONBOARD_END);
            candleSystem.setColor(CandleConstants.purple,    CandleConstants.STRIP_START,   CandleConstants.STRIP_END);
        }
        else
        {
            candleSystem.setColor(CandleConstants.red,    CandleConstants.ONBOARD_START, CandleConstants.ONBOARD_END);
            candleSystem.setColor(CandleConstants.red,    CandleConstants.STRIP_START,   CandleConstants.STRIP_END);
        }
    }
}
