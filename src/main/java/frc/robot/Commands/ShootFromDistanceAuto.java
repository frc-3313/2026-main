package frc.robot.Commands;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.constants.intakeArmConstants;
import frc.robot.constants.shooterConstants;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.IntakeArm;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.StateMachine;

public class ShootFromDistanceAuto extends Command {

    private final Shooter shooter;
    private final StateMachine stateMachine;
    private final Agitator agitator;
    private final IntakeArm IntakeArm;
    private final Timer timer;
    private boolean isStoppedForSpike = false;
    // --- Current spike detection constants ---
    // Tune CURRENT_THRESHOLD to just above your normal peak current while moving
    private static final double CURRENT_THRESHOLD = 40.0;   // Amps - adjust for your mechanism
    // How many consecutive periodic loops above threshold before we stop (20ms * 5 = 100ms)
    private static final int    SPIKE_COUNT_LIMIT = 5;
    // How long to stay stopped before allowing movement again (loops, 20ms each)
    private static final int    COOLDOWN_LOOPS    = 50;     // 1 second cooldown

    private int    currentSpikeCount  = 0;
    private int    cooldownCounter    = 0;
    private static final InterpolatingDoubleTreeMap distanceToRPM = new InterpolatingDoubleTreeMap();

    static {
        distanceToRPM.put(2.42, 4000.0);
        distanceToRPM.put(3.39, 4600.0);
        distanceToRPM.put(4.76, 5800.0);
    }

    public ShootFromDistanceAuto(Shooter shooter, StateMachine stateMachine, Agitator agitator, IntakeArm IntakeArm) {
        this.shooter = shooter;
        this.stateMachine = stateMachine;
        this.agitator = agitator;
        this.IntakeArm = IntakeArm;
        this.timer = new Timer();
        addRequirements(shooter, agitator, IntakeArm);
    }

    @Override
    public void initialize() {
        
        timer.reset();
    }

    @Override
    public void execute() {
        double distance = stateMachine.getDistanceToHub();
        double rpm = distanceToRPM.get(distance) * -1;
        shooter.runShooter(rpm);
        if(Math.abs(shooter.getShooterRPM()) > Math.abs(rpm) -5)
        {
            agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
            shooter.runIndexer(shooterConstants.IndexerSpeedTop);
            updateCurrentSpikeDetection();
            if(isStoppedForSpike)
            {
                IntakeArm.setHeight(intakeArmConstants.heightMIN);  

            }
            else
            {
                IntakeArm.setHeight(intakeArmConstants.heightMAX);  
            }
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopShooter();
        shooter.stopIndexer();
        agitator.StopAgitator();
    }
      // ---------------------------------------------------------------
  // Core spike-detection logic — call this every periodic loop
  // ---------------------------------------------------------------
  private void updateCurrentSpikeDetection()
  {
    // StatorCurrent = current into the motor windings, best for detecting mechanical load
    double statorCurrent = IntakeArm.getStatorCurrent();

    if (isStoppedForSpike)
    {
      // Count down the cooldown before allowing movement again
      cooldownCounter--;
      if (cooldownCounter <= 0)
      {
        isStoppedForSpike = false;
        currentSpikeCount = 0;
      }
    }
    else
    {
      // Accumulate consecutive samples above threshold
      if (statorCurrent > CURRENT_THRESHOLD)
      {
        currentSpikeCount++;
        if (currentSpikeCount >= SPIKE_COUNT_LIMIT)
        {
          // Confirmed spike — stop and enter cooldown
          isStoppedForSpike = true;
          cooldownCounter   = COOLDOWN_LOOPS;
          currentSpikeCount = 0;
        }
      }
      else
      {
        // Reset counter if current drops back below threshold
        currentSpikeCount = 0;
      }
    }

    // Telemetry for tuning
    SmartDashboard.putNumber("IntakeArm Stator Current", statorCurrent);
    SmartDashboard.putBoolean("IntakeArm Spike Stopped",  isStoppedForSpike);
    SmartDashboard.putNumber("IntakeArm Spike Count",     currentSpikeCount);
  }

}