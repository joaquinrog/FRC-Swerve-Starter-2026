// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;

/** Add your docs here. */
public class ModuleIOSim implements ModuleIO {

    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    private final double MAX_SPEED_MPS = 5.0;
    private final double MAX_TURN_RADPS = 25.0;

    private double currentDrivePos = 0.0;
    private double currentTurnPos = 0.0;

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        double dt = 0.02;

        double driveVel = (driveAppliedVolts / 12) * MAX_SPEED_MPS;
        double turnVel = (turnAppliedVolts / 12) * MAX_TURN_RADPS;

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
