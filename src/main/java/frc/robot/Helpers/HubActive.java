package frc.robot.Helpers;

import java.util.Optional;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class HubActive {
public String gameData;
public int isHubActive(String gameData) {
  Optional<Alliance> alliance = DriverStation.getAlliance();
  // If we have no alliance, we cannot be enabled, therefore no hub.
  if (alliance.isEmpty()) {
    return 0;
  }
  // Hub is always enabled in autonomous.
  if (DriverStation.isAutonomousEnabled()) {
    return 1;
  }
  // At this point, if we're not teleop enabled, there is no hub.
  if (!DriverStation.isTeleopEnabled()) {
    return 0;
  }

  // We're teleop enabled, compute.
  double matchTime = DriverStation.getMatchTime();

  // If we have no game data, we cannot compute, assume hub is active, as its likely early in teleop.
  if (gameData.isEmpty()) {
    return 1;
  }
  boolean redInactiveFirst = false;
  switch (gameData.charAt(0)) {
    case 'R' -> redInactiveFirst = true;
    case 'B' -> redInactiveFirst = false;
    default -> {
      // If we have invalid game data, assume hub is active.
      return 1;
    }
  }

  // Shift was is active for blue if red won auto, or red if blue won auto.
  boolean shift1Active = switch (alliance.get()) {
    case Red -> !redInactiveFirst;
    case Blue -> redInactiveFirst;
  };

  if (shift1Active)
  {
    if (matchTime > 130) {
        // Transition shift, hub is active.
        return 1;
    } else if (matchTime < 112 && matchTime > 105) {
      // Shift 1
      return  1;
    }else if (matchTime > 105) {
      // Shift 1
      return 1 ;
    } else if (matchTime < 87 && matchTime > 80) {
      // Shift 2 begins in 7 seconds, but shift 1 is still active, so both hubs are active.
      return 2;
    }else if (matchTime > 80) {
      // Shift 2
      return  0;
    } else if (matchTime < 62 && matchTime > 55) {
      // Shift 3 begins in 7 seconds, but shift 2 is still active, so both hubs are active.
      return  1;
    } else if (matchTime > 55) {
      // Shift 3
      return 1;
    } else if (matchTime < 37 && matchTime > 30) {
      // Shift 4 begins in 7 seconds, but shift 3 is still active, so both hubs are active.
      return 2;
    } else if (matchTime > 30) {
      // Shift 4
      return 0;
    } else {
      // End game, hub always active.
      return 1;
    }
  }
  else
  {
    if (matchTime > 130) {
        // Transition shift, hub is active.
        return 1;
    } else if (matchTime < 112 && matchTime > 105) {
      // Shift 1
      return 1;
    }else if (matchTime > 105) {
      // Shift 1
      return 0;
    } else if (matchTime < 87 && matchTime > 80) {
      // Shift 2 begins in 7 seconds, but shift 1 is still active, so both hubs are active.
      return 2;
    }else if (matchTime > 80) {
      // Shift 2
      return 1;
    } else if (matchTime < 62 && matchTime > 55) {
      // Shift 3 begins in 7 seconds, but shift 2 is still active, so both hubs are active.
      return 2;
    } else if (matchTime > 55) {
      // Shift 3
      return 0;
    } else if (matchTime < 37 && matchTime > 30) {
      // Shift 4 begins in 7 seconds, but shift 3 is still active, so both hubs are active.
      return 1;
    } else if (matchTime > 30) {
      // Shift 4
      return 1;
    } else {
      // End game, hub always active.
      return 1;
    }
  }
  
}
}