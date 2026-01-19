// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.DriveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DefaultDrive extends Command {
  /** Creates a new DefaultDrive. */

  private final DriveSubsystem drive;

  private final DoubleSupplier m_translationXSupplier;
  private final DoubleSupplier m_translationYSupplier;
  private final DoubleSupplier m_rotationSupplier;

  private final SlewRateLimiter xLimiter = new SlewRateLimiter(3.0);
  private final SlewRateLimiter yLimiter = new SlewRateLimiter(3.0);
  private final SlewRateLimiter rotLimiter = new SlewRateLimiter(3.0);

  private final boolean m_isFieldOriented;

  public DefaultDrive(DriveSubsystem drive,
      DoubleSupplier translationXSupplier,
      DoubleSupplier translationYSupplier,
      DoubleSupplier rotationSupplier,
      boolean isFieldOriented) {

    this.drive = drive;
    this.m_translationXSupplier = translationXSupplier;
    this.m_translationYSupplier = translationYSupplier;
    this.m_rotationSupplier = rotationSupplier;
    this.m_isFieldOriented = isFieldOriented;

    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(drive);
  }

  public DefaultDrive(DriveSubsystem drive,
      DoubleSupplier translationXSupplier,
      DoubleSupplier translationYSupplier,
      DoubleSupplier rotationSupplier) {
    this(drive, translationXSupplier, translationYSupplier,
        rotationSupplier, true);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    double xInput = MathUtil.applyDeadband(
        m_translationXSupplier.getAsDouble(), 0.1);

    double yInput = MathUtil.applyDeadband(
        m_translationYSupplier.getAsDouble(), 0.1);

    double rotInput = MathUtil.applyDeadband(
        m_rotationSupplier.getAsDouble(), 0.1);

    double xSpeed = xLimiter.calculate(xInput) * DriveConstants.kMaxSpeedMPS;
    double ySpeed = yLimiter.calculate(yInput) * DriveConstants.kMaxSpeedMPS;
    double rotSpeed = rotLimiter.calculate(rotInput) * DriveConstants.kTurnSpeedRPS;

    drive.drive(xSpeed, ySpeed, rotSpeed, m_isFieldOriented);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
