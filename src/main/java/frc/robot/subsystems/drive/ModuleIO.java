package frc.robot.subsystems.drive;

public interface ModuleIO {

    public static class ModuleIOInputs {
        public double drivePositionMeters = 0.0;
        public double driveVelocityMPS = 0.0;

        public double turnPositionRad = 0.0;
        public double turnVelocityRPS = 0.0;
    }

    public default void updateInputs(ModuleIOInputs inputs) {
    }

    public default void setDriveVoltage(double volts) {
    }

    public default void setTurnVoltage(double volts) {
    }
    
}