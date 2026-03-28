package frc.robot.Commands.Vision;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.StateMachine;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.*;
import com.ctre.phoenix6.swerve.SwerveRequest;

public class AimCenterHub extends Command {

    private final CommandSwerveDrivetrain drivetrain;

    private final CommandXboxController driveController;
    private final PIDController rotationPID = new PIDController(4, 0.1, 0.2);
    
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(3);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(3);
    private final double maxSpeed;
    private final double maxAngularRate;
    private final StateMachine stateMachine;
         // Switch to RobotCentric
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric();

    public AimCenterHub(
            CommandSwerveDrivetrain drivetrain,
            CommandXboxController driveController,
            double maxSpeed,
            double maxAngularRate,
            StateMachine stateMachine) {

        this.drivetrain = drivetrain;
        this.driveController = driveController;
        this.maxSpeed = maxSpeed;
        this.maxAngularRate = maxAngularRate;
        this.stateMachine = stateMachine;

        rotationPID.enableContinuousInput(-Math.PI, Math.PI);
        rotationPID.setTolerance(Math.toRadians(.1));

        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        xLimiter.reset(0);
        yLimiter.reset(0);
        rotationPID.reset();
    }

    @Override
    public void execute() {

        Pose2d robotPose = drivetrain.getState().Pose;
        Translation2d hub = stateMachine.getHubPosition();

        // Vector from robot to hub in field frame
        Translation2d toHub = hub.minus(robotPose.getTranslation());

        // Angle from robot to hub in field frame
        double targetAngle = Math.atan2(toHub.getY(), toHub.getX());

        // We want the BACK of the robot to face the hub (shooter faces away),
        // so add π to point the front away from the hub.
        // Remove this +PI if your scoring mechanism is on the front.
        double desiredHeading = MathUtil.angleModulus(targetAngle + Math.PI);

        double currentAngle = robotPose.getRotation().getRadians();

        double omega = rotationPID.calculate(currentAngle, desiredHeading);

        // Clamp omega to maxAngularRate
        omega = MathUtil.clamp(omega, -maxAngularRate, maxAngularRate);

        // Get joystick inputs — field-relative translation converted to robot-relative
        double joyX = driveController.getLeftX();
        double joyY = driveController.getLeftY();

        // Apply deadband
        joyX = Math.abs(joyX) > 0.1 ? joyX : 0.0;
        joyY = Math.abs(joyY) > 0.1 ? joyY : 0.0;

        // Convert field-relative joystick to robot-relative by rotating by -heading
        // This lets the driver push "forward" on the stick and move forward on the field
        // even though we're in robot-centric mode
        double robotVx = joyY * maxSpeed; // forward on stick = +X on field
        double robotVy = joyX * maxSpeed; // left on stick = +Y on field

        robotVx = xLimiter.calculate(robotVx);
        robotVy = yLimiter.calculate(robotVy);

        drivetrain.setControl(
            drive
                .withVelocityX(robotVx)
                .withVelocityY(robotVy)
                .withRotationalRate(omega)
        );

        // boolean toClose, toFar;
        // if(filteredDistance < 2.5)
        //     toClose = false;
        // else
        //     toClose = true;
        // if(filteredDistance > 2.9)
        //     toFar = false;
        // else
        //     toFar = true;
        // SmartDashboard.putBoolean("To Close", toClose);
        // SmartDashboard.putBoolean("To Far", toFar);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}