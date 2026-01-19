// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DefaultDrive;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.DriveSubsystem;

public class RobotContainer {

  private final CommandXboxController m_driverController = new CommandXboxController(
      OperatorConstants.kDriverControllerPort);

  public final DriveSubsystem drive = new DriveSubsystem();

  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    configureBindings();
    configureAutoSelector();

    drive.setDefaultCommand(
        new DefaultDrive(
          drive,
            () -> -m_driverController.getLeftY(),
            () -> -m_driverController.getLeftX(),
            () -> -m_driverController.getRightX()));
  }

  private void configureBindings() {
    m_driverController.a().onTrue(new InstantCommand(drive::zeroHeading));

    m_driverController.x().onTrue(new DriveToPose(drive,
        0, 0));

    m_driverController.y().onTrue(new DriveToPose(drive,
        5, 5));
  }

  private void configureAutoSelector() {

    autoChooser.setDefaultOption("Do Nothing", Commands.none());

    autoChooser.addOption("Ir a 2, 1",
        new DriveToPose(drive, 2, 1));

    autoChooser.addOption("Ir a 4, 2",
        new DriveToPose(drive, 4, 2));

    SmartDashboard.putData("Auto Chooser", autoChooser);

  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
