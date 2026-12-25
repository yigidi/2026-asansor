package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorSubsystemIO {
    @AutoLog
    class ElevatorSubysytemIOInputs {
        public boolean elevatorMotor1Connected = false;

        public double elevatorMotor1Position = 0.0;

        public double elevatorMotor1Velocity = 0.0;

        public double elevatorMotor1AppliedVolts = 0.0;

        public double elevatorMotor1CurrentAmps = 0.0;

        public double elevatorMotor1TempCelsius = 0.0;

         public boolean elevatorMotor2Connected = false;

        public double elevatorMotor2Position = 0.0;

        public double elevatorMotor2Velocity = 0.0;

        public double elevatorMotor2AppliedVolts = 0.0;

        public double elevatorMotor2CurrentAmps = 0.0;

        public double elevatorMotor2TempCelsius = 0.0;
    } 

    default void updateInputs(ElevatorSubysytemIOInputs inputs){}

    public void setElevatorVoltage(double voltage);

    public void stopElevator();
}


