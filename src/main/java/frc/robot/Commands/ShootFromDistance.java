package frc.robot.Commands;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.AgitatorConstants;
import frc.robot.constants.shooterConstants;
import frc.robot.subsystems.Agitator;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.StateMachine;

public class ShootFromDistance extends Command {

    private final Shooter shooter;
    private final StateMachine stateMachine;
    private final Agitator agitator;
    private final Intake intake;

    private static final InterpolatingDoubleTreeMap distanceToRPM = new InterpolatingDoubleTreeMap();

    static {
        distanceToRPM.put(2.42, 4200.0);
        distanceToRPM.put(3.39, 4600.0);
        distanceToRPM.put(4.76, 5800.0);
    }

    public ShootFromDistance(Shooter shooter, StateMachine stateMachine, Agitator agitator, Intake intake) {
        this.shooter = shooter;
        this.stateMachine = stateMachine;
        this.agitator = agitator;
        this.intake = intake;
        addRequirements(shooter, agitator, intake);
    }

    @Override
    public void initialize() {
        
    }

    @Override
    public void execute() {
        double distance = stateMachine.getDistanceToHub();
        double rpm = distanceToRPM.get(distance) * -1;
        shooter.runShooter(rpm);
        if(Math.abs(shooter.getShooterRPM()) > Math.abs(rpm) -30)
        {
            agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
            shooter.runIndexer(shooterConstants.IndexerSpeedTop);
            intake.RunIntake(.1);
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
        intake.StopIntake();
    }
}