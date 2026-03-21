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
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.lang.Thread.State;

import com.ctre.phoenix6.swerve.SwerveRequest;

public class AimCenterHubWithLead extends Command {

    private final CommandSwerveDrivetrain drivetrain;
    private final CommandXboxController driveController;
    private final StateMachine stateMachine;
    private final PIDController rotationPID = new PIDController(4, 0.1, 0.2);

    private final SlewRateLimiter xLimiter = new SlewRateLimiter(3);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(3);
    private final double maxSpeed;
    private final double maxAngularRate;
    private final LinearFilter distanceFilter = LinearFilter.movingAverage(10);
    private static final InterpolatingDoubleTreeMap distanceToFlightTime = new InterpolatingDoubleTreeMap();

    static {
        // You'll need to measure these empirically — these are starting estimates
        // At close range the ball is slower (lower RPM) so flight time per meter is higher
        // At long range the ball is faster (higher RPM) so flight time per meter is lower
        //distanceToFlightTime.put(2.42, 0.9); // 1m  @ 4000 RPM — slow, short flight
        distanceToFlightTime.put(2.42, 1.0); // 1m  @ 4000 RPM — slow, short flight
        distanceToFlightTime.put(3.13, 1.2); // 3m  @ ~5150 RPM — mid range

        //distanceToFlightTime.put(3.13, 1.0); // 3m  @ ~5150 RPM — mid range
        distanceToFlightTime.put(4.76, 1.25); // 5m  @ 6300 RPM — fast, long flight
    }       

    // Smoothing filter for lateral velocity to avoid jittery lead angle
    private final LinearFilter lateralVelocityFilter = LinearFilter.movingAverage(5);

    private static final Translation2d BLUE_HUB = new Translation2d(4.625594, 4.02);
    private static final double FIELD_LENGTH = 16.54;

    /**
     * Tunable: how long the ball is in the air per meter of distance (seconds/meter).
     * At 5m distance with 0.07 s/m → 0.35s flight time.
     * Increase if shots are trailing behind the direction of travel,
     * decrease if shots are leading too far ahead.
     */
    private static final double FLIGHT_TIME_PER_METER = 0.07;

    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric();

    public AimCenterHubWithLead(
            CommandSwerveDrivetrain drivetrain,
            CommandXboxController driveController,
            double maxAngularRate, 
            StateMachine stateMachine) {

        this.drivetrain = drivetrain;
        this.driveController = driveController;
        this.maxSpeed = stateMachine.getMaxSpeed();
        this.maxAngularRate = maxAngularRate;
        this.stateMachine = stateMachine;
        rotationPID.enableContinuousInput(-Math.PI, Math.PI);
        rotationPID.setTolerance(Math.toRadians(.1));

        addRequirements(drivetrain);
    }

    private Translation2d getHubPosition() {
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            return new Translation2d(FIELD_LENGTH - BLUE_HUB.getX(), BLUE_HUB.getY());
        }
        return BLUE_HUB;
    }

    @Override
    public void initialize() {
        xLimiter.reset(0);
        yLimiter.reset(0);
        rotationPID.reset();
        lateralVelocityFilter.reset();
    }

    @Override
    public void execute() {

        Pose2d robotPose = drivetrain.getState().Pose;
        Translation2d hub = getHubPosition();

        // Vector from robot to hub in field frame
        Translation2d toHub = hub.minus(robotPose.getTranslation());

        double distance = toHub.getNorm();

        // ── Lead target calculation ───────────────────────────────────────
        // Get robot velocity in field frame from the drivetrain state
        Translation2d robotVelocity = new Translation2d(
            drivetrain.getState().Speeds.vxMetersPerSecond,
            drivetrain.getState().Speeds.vyMetersPerSecond
        );

        // Unit vector pointing from robot toward the hub
        Translation2d toHubUnit = toHub.div(distance);

        // Unit vector perpendicular to the hub direction (lateral axis)
        // Rotating 90° gives us the axis across which lateral motion matters
        Translation2d lateralAxis = new Translation2d(-toHubUnit.getY(), toHubUnit.getX());

        // How fast the robot is moving laterally relative to the hub
        // (dot product of velocity with the lateral axis)
        double lateralSpeed = robotVelocity.getX() * lateralAxis.getX()
                            + robotVelocity.getY() * lateralAxis.getY();

        // Smooth it to avoid jitter causing aim to jump around
        double filteredLateralSpeed = lateralVelocityFilter.calculate(lateralSpeed);

        // Estimated flight time scales with distance
        double flightTime = distanceToFlightTime.get(stateMachine.getDistanceToHub());

        // How far the ball will drift laterally during flight
        double lateralDrift = filteredLateralSpeed * flightTime;

        // Convert lateral drift to an angle offset using small-angle approximation
        // leadAngle = atan(drift / distance) — positive = lead left, negative = lead right
        double leadAngle = Math.atan2(-lateralDrift, stateMachine.getDistanceToHub());

        // ── Heading calculation ───────────────────────────────────────────
        double targetAngle = Math.atan2(toHub.getY(), toHub.getX());

        // Add PI to point the back of the robot at the hub (shooter faces away)
        // Subtract leadAngle to offset aim ahead of the robot's lateral motion
        double desiredHeading = MathUtil.angleModulus(targetAngle + Math.PI - leadAngle);

        double currentAngle = robotPose.getRotation().getRadians();
        double omega = MathUtil.clamp(
            rotationPID.calculate(currentAngle, desiredHeading),
            -maxAngularRate,
            maxAngularRate
        );

        // ── Driver translation input ──────────────────────────────────────
        double joyX = driveController.getLeftX();
        double joyY = driveController.getLeftY();

        joyX = Math.abs(joyX) > 0.1 ? joyX : 0.0;
        joyY = Math.abs(joyY) > 0.1 ? joyY : 0.0;

        double robotVx = xLimiter.calculate(joyY * maxSpeed);
        double robotVy = yLimiter.calculate(joyX * maxSpeed);

        drivetrain.setControl(
            drive
                .withVelocityX(robotVx)
                .withVelocityY(robotVy)
                .withRotationalRate(omega)
        );

        // ── SmartDashboard ────────────────────────────────────────────────
        SmartDashboard.putNumber("Hub/Target Angle (deg)", Math.toDegrees(desiredHeading));
        SmartDashboard.putNumber("Hub/Robot Angle (deg)",  Math.toDegrees(currentAngle));
        SmartDashboard.putNumber("Hub/Rotation Output",    omega);
        SmartDashboard.putNumber("Hub/Lateral Speed (m/s)", filteredLateralSpeed);
        SmartDashboard.putNumber("Hub/Lead Angle (deg)",   Math.toDegrees(leadAngle));
        SmartDashboard.putNumber("Hub/Flight Time (s)",    flightTime);
        SmartDashboard.putBoolean("Hub/Aimed",             rotationPID.atSetpoint());

    }

    @Override
    public boolean isFinished() {
        return false;
    }
}