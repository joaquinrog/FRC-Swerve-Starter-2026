// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.DriveConstants;

/** Add your docs here. */
public class ModuleIOSim implements ModuleIO {

    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    private double currentDrivePos = 0.0;
    private double currentTurnPos = 0.0;

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        double dt = 0.02; //20ms que es el paso del tiempo en el robot

        double driveVel = (driveAppliedVolts / 12) * DriveConstants.kMaxSpeedMPS;
        double turnVel = (turnAppliedVolts / 12) * DriveConstants.kTurnSpeedRPS;

        currentDrivePos += driveVel * dt;
        currentTurnPos += turnVel * dt;

        inputs.drivePositionMeters = currentDrivePos;
        inputs.driveVelocityMPS = driveVel;

        inputs.turnPositionRad = currentTurnPos;
        inputs.turnVelocityRPS = turnVel;
    }

    @Override
    public void setDriveVoltage(double volts) {
        this.driveAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
    }

    @Override
    public void setTurnVoltage(double volts) {
        this.turnAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
    }

}
