// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.Commands.*;
import frc.robot.Commands.Auto.AutoShootCMD;
import frc.robot.Commands.Vision.*;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.*;
import frc.robot.constants.climbConstants;
import frc.robot.constants.shooterConstants;

public class RobotContainer {
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
    private final SendableChooser<Command> autoChooser;

    final CANdleSystem candleSystem = new CANdleSystem();
    final StateMachine stateMachine = new StateMachine(candleSystem);
    public final  CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain(stateMachine);

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(stateMachine.getMaxSpeed() * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    //private final test m_test = new test();
    private final IntakeArm m_intakeArm = new IntakeArm();
    private final Climb m_Climb = new Climb();
    private final Telemetry logger = new Telemetry(stateMachine.getMaxSpeed());
    private final Intake m_intake = new Intake();
    private final Shooter m_Shooter = new Shooter();
    private final Agitator m_Agitator = new Agitator();
    private final CommandXboxController driveController = new CommandXboxController(0);
    private final CommandXboxController operatorController = new CommandXboxController(1);
    
    public RobotContainer() {
        //NamedCommands.registerCommand("CoralCMD", new ShooterCMD(m_Shooter, m_Agitator, stateMachine, MaxAngularRate));
        NamedCommands.registerCommand("AutoIntakeCMD", new IntakeCMD(m_intake, m_intakeArm, m_Shooter));
        NamedCommands.registerCommand("AutoShooterCMD", new ShootFromDistanceAuto(m_Shooter,  stateMachine, m_Agitator, m_intake, m_intakeArm));
        NamedCommands.registerCommand("StopIntake", new StopIntakeCMD(m_intake, m_Shooter));
        NamedCommands.registerCommand("ClimbUp", new ClimbCMDPID(m_Climb, climbConstants.LeftMAX_HEIGHT));
        NamedCommands.registerCommand("ClimbUp", new ClimbCMDPID(m_Climb, climbConstants.LeftMIN_HEIGHT));

        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);
        configureBindings();
    
    }
        
        
    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-driveController.getLeftY() * stateMachine.getMaxSpeed()) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * stateMachine.getMaxSpeed()) // Drive left with negative X (left)
                    .withRotationalRate(-driveController.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        
        m_intakeArm.setDefaultCommand(new IntakeOpenLoop(m_intakeArm, operatorController));
        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        driveController.a().whileTrue(drivetrain.applyRequest(() -> brake));
        driveController.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-driveController.getLeftY(), -driveController.getLeftX()))
        ));
        driveController.start().onTrue(new ZeroGyro(drivetrain));
        driveController.back().onTrue(new driverResetPoseCMD(drivetrain));


        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        // driveController.back().and(driveController.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        // driveController.back().and(driveController.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        // driveController.start().and(driveController.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        // driveController.start().and(driveController.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        driveController.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
        drivetrain.registerTelemetry(logger::telemeterize);
        driveController.rightBumper().toggleOnTrue(new AimCenterHub(drivetrain, driveController, stateMachine.getMaxSpeed(), MaxAngularRate, stateMachine));
        //driveController.rightBumper().toggleOnTrue(new AimCenterHubWithDistance(drivetrain, driveController, stateMachine, MaxAngularRate));

        // operatorController.povDown().onTrue(new ClimbCMDPID(m_Climb, stateMachine,  climbConstants.LeftclimbDown, climbConstants.RightclimbDown));
        // operatorController.povUp().onTrue(new ClimbCMDPID(m_Climb, stateMachine, climbConstants.LeftclimbUp, climbConstants.RightclimbUp));
        operatorController.rightBumper().whileTrue(new ShootFromDistance(m_Shooter,  stateMachine, m_Agitator, m_intake));
        //operatorController.rightBumper().whileTrue(new ShooterCMD(m_Shooter,  m_Agitator, shooterConstants.ShooterCRUISE_VELOCITY));
        operatorController.leftBumper().whileTrue(new ShootFromDistanceAuto(m_Shooter, stateMachine, m_Agitator, m_intake, m_intakeArm));


        //operatorController.leftBumper().whileTrue(new ShooterCMD(m_Shooter,  m_Agitator, shooterConstants.PassSpeed));
        operatorController.a().onTrue(new IntakeCMD(m_intake, m_intakeArm, m_Shooter));
        operatorController.b().onTrue(new StopIntakeCMD(m_intake, m_Shooter));
        operatorController.x().onTrue(new StopEverything(m_intake, m_intakeArm, m_Agitator, m_Climb, drivetrain, m_Shooter));      
        operatorController.y().onTrue(new IntakeUpCMD(m_intakeArm, m_intake, m_Agitator, m_Shooter));
        operatorController.back().onTrue(new ClimbCMDOpenLoop(m_Climb, operatorController));

    }
        
    public Command getAutonomousCommand() {
        // Simple drive forward auton
        return autoChooser.getSelected();
        //return new Command() {};
            
            
    }
}
