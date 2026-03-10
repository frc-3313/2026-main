package frc.robot.Commands.Vision;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.ctre.phoenix6.swerve.SwerveRequest;

public class AimCenterHub extends Command {

    private final CommandSwerveDrivetrain drivetrain;

    private final CommandXboxController driveController;
    
        private final PIDController rotationPID = new PIDController(4, 0.1, 0.2);
    
        private final SlewRateLimiter xLimiter = new SlewRateLimiter(3);
        private final SlewRateLimiter yLimiter = new SlewRateLimiter(3);
        private final double maxSpeed;
        private final double MaxAngularRate;
        private final LinearFilter distanceFilter = LinearFilter.movingAverage(10);
    
        private static final Translation2d BLUE_HUB = new Translation2d(4.5, 3.93);
    
        private static final double FIELD_LENGTH = 16.54;
        private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric();
                
    
    public  AimCenterHub(
            CommandSwerveDrivetrain drivetrain,
            CommandXboxController drivercController, 
            double maxSpeed,
            double MaxAngularRate) {
    
            this.drivetrain = drivetrain;
            this.driveController = drivercController;
            this.maxSpeed = maxSpeed;
            this.MaxAngularRate = MaxAngularRate;

        rotationPID.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(drivetrain);
    }

    private Translation2d getHubPosition() {

        var alliance = DriverStation.getAlliance();

        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            return new Translation2d(
                FIELD_LENGTH - BLUE_HUB.getX(),
                BLUE_HUB.getY()
            );
        }

        return BLUE_HUB;
    }

    @Override
    public void execute() {

        Pose2d robotPose = drivetrain.getState().Pose;

        Translation2d hub = getHubPosition();

        Translation2d toHub = hub.minus(robotPose.getTranslation());

        double distance = toHub.getNorm();

        double filteredDistance = distanceFilter.calculate(distance);

        double targetAngle = Math.atan2(toHub.getY(), toHub.getX());

        double currentAngle = robotPose.getRotation().getRadians();
        if(currentAngle > 0)
        {
            currentAngle -= Math.PI;
        }
        else
        {
            currentAngle += Math.PI;

        }
        double omega = rotationPID.calculate(currentAngle, targetAngle);

        // rotation feedforward
        double angleError = Math.abs(currentAngle - targetAngle);
        omega += Math.copySign(0.5 * angleError, omega) * MaxAngularRate;

        double vx = 0;
        if(Math.abs(driveController.getLeftX()) >.1) 
        {
            vx = xLimiter.calculate(-driveController.getLeftX()* maxSpeed);
        }

        double vy = 0;
        if(Math.abs(-driveController.getLeftY()) >.1) 
        {
            vy = yLimiter.calculate(driveController.getLeftY()* maxSpeed);
        }
        drivetrain.setControl(
            drive.withVelocityX(vy)
                .withVelocityY(vx)
                .withRotationalRate(omega)
        );
        SmartDashboard.putNumber("Distance To Hub (m)", filteredDistance);
        SmartDashboard.putNumber("Target Angle", Math.toDegrees(targetAngle));
        SmartDashboard.putNumber("Robot Angle", Math.toDegrees(currentAngle));
        SmartDashboard.putNumber("Rotation Output", omega);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}