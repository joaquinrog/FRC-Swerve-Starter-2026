// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.drive.DriveSubsystem;

public class RobotContainer {

  private final CommandXboxController m_driverController = new CommandXboxController(
      OperatorConstants.kDriverControllerPort);

  public final DriveSubsystem drive = new DriveSubsystem();

  public RobotContainer() {
    configureBindings();

    drive.setDefaultCommand(new RunCommand(() -> drive.drive(
        -m_driverController.getLeftY() * DriveConstants.kMaxSpeedMPS,
        -m_driverController.getLeftX() * DriveConstants.kMaxSpeedMPS,
        -m_driverController.getRightX() * 5.0
        // -m_driverController.getLeftTriggerAxis() si tienen Teclado
        , false), drive));
  }

  private void configureBindings() {
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
