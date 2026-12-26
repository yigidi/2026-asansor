package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Voltage;

public interface ElevatorIO {
    @AutoLog
    public static class ElevatorIOInputs {
        public boolean leaderConnected = false;
        public boolean followerConnected = false;
        public double positionMeters = 0.0;
        public double velocityMetersPerSec = 0.0;
        public double leaderAppliedVolts = 0.0;
        public double followerAppliedVolts = 0.0;
        public double leaderStatorCurrentAmps = 0.0;
        public double followerStatorCurrentAmps = 0.0;
        public double leaderSupplyCurrentAmps = 0.0;
        public double followerSupplyCurrentAmps = 0.0;
        public double leaderTempCelsius = 0.0;
        public double followerTempCelsius = 0.0;
    }

    default void updateInputs(ElevatorIOInputs inputs) {}

    public void setPosition(double meters);

    public void setSysIdVoltage(Voltage volts);

    public void neutralMotors();

}
