// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.shuffleboard.EventImportance;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.VisionConstants;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
        DriverStation.silenceJoystickConnectionWarning(true);
        SignalLogger.setPath("/media/sda1/");
        SignalLogger.start();

    }

    @Override
    public void robotInit() {
        // ... your other init code (subsystem creation, RobotContainer, etc.) ...

        // Register Shuffleboard event markers for command lifecycle
        CommandScheduler.getInstance()
            .onCommandInitialize(
                command ->
                    Shuffleboard.addEventMarker(
                        "Command initialized: " + command.getName(),
                        EventImportance.kNormal));

        CommandScheduler.getInstance()
            .onCommandInterrupt(
                command ->
                    Shuffleboard.addEventMarker(
                        "Command interrupted: " + command.getName(),
                        EventImportance.kNormal));

        CommandScheduler.getInstance()
            .onCommandFinish(
                command ->
                    Shuffleboard.addEventMarker(
                        "Command finished: " + command.getName(),
                        EventImportance.kNormal));
        m_robotContainer.drivetrain.zeroGyroAuto();
        // Optional: also add the scheduler itself to Shuffleboard/SmartDashboard for live view
        Shuffleboard.getTab("Commands").add("Scheduler", CommandScheduler.getInstance());
        // or SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());
            LimelightHelpers.SetIMUMode(VisionConstants.LEFT, 1); //

    }
    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run(); 
         SmartDashboard.putData(CommandScheduler.getInstance());

    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        // if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red)
        //     this.m_robotContainer.drivetrain.getPigeon2().setYaw(180);
        // else
        //     this.m_robotContainer.drivetrain.getPigeon2().setYaw(0);
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();
        
        m_autonomousCommand.schedule();
        // if (m_autonomousCommand != null) 
        // {
        // SequentialCommandGroup autoCommand;
        // if(DriverStation.getAlliance().get() == DriverStation.Alliance.Blue)
        // {                
        //     autoCommand =  m_robotContainer.drivetrain.updateVisionCommand().andThen(new WaitCommand(.2)).andThen(m_autonomousCommand);
        // }
        // else
        // {
        //     autoCommand = m_robotContainer.drivetrain.updateVisionCommand().andThen(new WaitCommand(.2)).andThen(m_autonomousCommand);
        // }
        //     autoCommand.schedule();
        // }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}
