// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  private final SwerveModule[] modules;
  private final Field2d field = new Field2d();
  private final SwerveDriveOdometry odometry;
  private double simGyro = 0.0;

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {

    modules = new SwerveModule[] {
        new SwerveModule(new ModuleIOSim(), 0),
        new SwerveModule(new ModuleIOSim(), 1),
        new SwerveModule(new ModuleIOSim(), 2),
        new SwerveModule(new ModuleIOSim(), 3)
    };

    odometry = new SwerveDriveOdometry(
        DriveConstants.kDriveKinematics,
        new Rotation2d(0),
        getModulePositions());

    SmartDashboard.putData("Cancha #", field);
  }

  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        modules[0].getPosition(),
        modules[1].getPosition(),
        modules[2].getPosition(),
        modules[3].getPosition()
    };
  }

  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {

    var speeds = fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rot, new Rotation2d())
        : new ChassisSpeeds(xSpeed, ySpeed, rot);

    SwerveModuleState[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);

    SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, DriveConstants.kMaxSpeedMPS);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(moduleStates[i]);
    }
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    for (var module : modules) {
      module.periodic();
    }

    var chassisSpeeds = DriveConstants.kDriveKinematics.toChassisSpeeds(
        modules[0].getState(), modules[1].getState(),
        modules[2].getState(), modules[3].getState());
    simGyro += chassisSpeeds.omegaRadiansPerSecond * 0.02;

    odometry.update(
        new Rotation2d(simGyro),
        getModulePositions());

    field.setRobotPose(odometry.getPoseMeters());
  }
}
