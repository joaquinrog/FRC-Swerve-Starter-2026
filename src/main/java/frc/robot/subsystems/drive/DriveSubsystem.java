// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  private final SwerveModule[] modules;
  private final Field2d field = new Field2d();
  private final SwerveDriveOdometry odometry;
  private double simGyro = 0.0;

  private final Mechanism2d mechCanvas = new Mechanism2d(1, 1);
  private final MechanismLigament2d[] moduleLigaments = new MechanismLigament2d[4];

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

    MechanismRoot2d rootFL = mechCanvas.getRoot("FL", 0.2, 0.8);
    MechanismRoot2d rootFR = mechCanvas.getRoot("FR", 0.8, 0.8);
    MechanismRoot2d rootBL = mechCanvas.getRoot("BL", 0.2, 0.2);
    MechanismRoot2d rootBR = mechCanvas.getRoot("BR", 0.8, 0.2);

    moduleLigaments[0] = rootFL.append(new MechanismLigament2d("FL_Arrow",
        0.1, 90, 6, new Color8Bit(Color.kRed)));
    moduleLigaments[1] = rootFR.append(new MechanismLigament2d("FR_Arrow",
        0.1, 90, 6, new Color8Bit(Color.kGreen)));

    moduleLigaments[2] = rootBL.append(new MechanismLigament2d("BL_Arrow",
        0.1, 90, 6, new Color8Bit(Color.kBlue)));
    moduleLigaments[3] = rootBR.append(new MechanismLigament2d("BR_Arrow",
        0.1, 90, 6, new Color8Bit(Color.kYellow)));

    SmartDashboard.putData("Swerve Simulación", mechCanvas);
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

  public Rotation2d getRotation() {
    return new Rotation2d(simGyro);
    // En un robot real sería la rotación del giroscopio que tengamos
  }

  public void zeroHeading() {
    simGyro = 0.0;

    odometry.resetPosition(getRotation(),
        getModulePositions(),
        new Pose2d(odometry.getPoseMeters().getTranslation(),
            new Rotation2d(0)));
  }

  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {

    var speeds = fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rot, getRotation())
        : new ChassisSpeeds(xSpeed, ySpeed, rot);

    SwerveModuleState[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);

    SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, DriveConstants.kMaxSpeedMPS);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(moduleStates[i]);
    }
  }

  public void stop() {
    drive(0, 0, 0, false);
  }

  public Pose2d getPose() {
    return odometry.getPoseMeters();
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

    for (int i = 0; i < 4; i++) {
      SwerveModuleState state = modules[i].getState();

      moduleLigaments[i].setAngle(state.angle);

      double speedFactor = state.speedMetersPerSecond / DriveConstants.kMaxSpeedMPS;
      moduleLigaments[i].setLength(0.1 + (speedFactor * 0.2));
    }
  }
}
