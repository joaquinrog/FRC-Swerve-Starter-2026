// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DriveToPose extends Command {
  private final DriveSubsystem drive;
  private final double targetX;
  private final double targetY;

  private static final double KP = 2.0;

  private static final double METERS_OFFSET = 0.05;

  /** Creates a new DriveToPose. */
  public DriveToPose(DriveSubsystem drive, double targetX, double targetY) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.drive = drive;
    this.targetX = targetX;
    this.targetY = targetY;

    addRequirements(drive);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    Pose2d currentPose = drive.getPose();

    double xErrror = targetX - currentPose.getX();
    double yErrror = targetY - currentPose.getY();

    double xSpeed = xErrror * KP;
    double ySpeed = yErrror * KP;

    drive.drive(xSpeed, ySpeed, 0, true);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {

    Pose2d currentPose = drive.getPose();

    double distance = Math.sqrt(
        Math.pow(targetX - currentPose.getX(), 2) +
            Math.pow(targetY - currentPose.getY(), 2));

    return distance < METERS_OFFSET;
  }
}
