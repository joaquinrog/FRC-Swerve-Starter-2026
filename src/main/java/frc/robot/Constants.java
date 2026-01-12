// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

/** Add your docs here. */
public class Constants {

    public static class OperatorConstants {
        public static final int kDriverControllerPort = 0;
    }

    public static final class DriveConstants {

        public static final double kTrackWidth = 0.6;
        public static final double kWheelBase = 0.6;

        // Posiciones de los módulos respecto al centro del robot (NWU: +X Front, +Y
        // Left)
        public static final Translation2d[] kModuleTranslations = {
                new Translation2d(kWheelBase / 2.0, kTrackWidth / 2.0), // Front Left
                new Translation2d(kWheelBase / 2.0, -kTrackWidth / 2.0), // Front Right
                new Translation2d(-kWheelBase / 2.0, kTrackWidth / 2.0), // Back Left
                new Translation2d(-kWheelBase / 2.0, -kTrackWidth / 2.0) // Back Right
        };

        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                kModuleTranslations[0],
                kModuleTranslations[1],
                kModuleTranslations[2],
                kModuleTranslations[3]);

        public static final double kMaxSpeedMPS = 1.5;

        public static final double kTurnSpeedRPS = 5.0;
    }

}
