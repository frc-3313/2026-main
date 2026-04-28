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

public class PassCMD extends Command {

    private final Shooter shooter;
    private final Agitator agitator;
    private final Intake intake;

    public PassCMD(Shooter shooter, StateMachine stateMachine, Agitator agitator, Intake intake) {
        this.shooter = shooter;
        this.agitator = agitator;
        this.intake = intake;
        addRequirements(shooter, agitator, intake);
    }

    @Override
    public void initialize() {
        
    }

    @Override
    public void execute() {
        shooter.runShooter(-6000);
        if(Math.abs(shooter.getShooterRPM()) > Math.abs(5900))
        {
            agitator.RunAgitator(AgitatorConstants.AgitatorSpeed);
            shooter.runIndexer(shooterConstants.IndexerSpeedTop);
            intake.RunIntake(.6);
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