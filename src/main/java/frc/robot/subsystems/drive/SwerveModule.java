// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.DriveConstants;

/** Add your docs here. */
public class SwerveModule {
    private final ModuleIO io;
    private final ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
    private final int index;

    public SwerveModule(ModuleIO io, int index) {
        this.io = io;
        this.index = index;
    }

    public void periodic() {
        io.updateInputs(inputs);
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(inputs.driveVelocityMPS,
                new Rotation2d(inputs.turnPositionRad));
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(inputs.drivePositionMeters,
                new Rotation2d(inputs.turnPositionRad));
    }

    public void runSetpoint(SwerveModuleState targetState) {
        var currentState = getState();

        SwerveModuleState optimizedState = new SwerveModuleState(
                targetState.speedMetersPerSecond, targetState.angle);
        optimizedState.optimize(currentState.angle);

        Rotation2d currentAngle = new Rotation2d(inputs.turnPositionRad);

        double angleError = optimizedState.angle.minus(currentAngle).getRadians();

        double Kp = 20.0;

        // Control del Giro
        double turnVolts = angleError * Kp;

        // Control del Avance
        double driveVolts = (optimizedState.speedMetersPerSecond / DriveConstants.kMaxSpeedMPS) * 12.0;

        io.setDriveVoltage(driveVolts);
        io.setTurnVoltage(turnVolts);
    }

}
