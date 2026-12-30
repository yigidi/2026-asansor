package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotController;

/**
 * Bilgisayardaki asansör. Motor ayarları ve kontrol kodu RealElevator'dan aynen gelir, burada
 * yalnızca mekanizmanın fiziği eklenir.
 */
public class ElevatorSim extends RealElevator {
  private static final double LOOP_SECONDS = 0.02;

  // Metre cinsinden asansör hareketini motor (rotor) dönüşüne çevirir
  private static final double ROTOR_ROTATIONS_PER_METER =
      ElevatorConstants.GEARING / ElevatorConstants.METERS_PER_ROTATION;

  // WPILib'in fizik sınıfının adı da ElevatorSim olduğu için tam adıyla yazılır
  private final edu.wpi.first.wpilibj.simulation.ElevatorSim physics =
      new edu.wpi.first.wpilibj.simulation.ElevatorSim(
          ElevatorConstants.SIM_KV,
          ElevatorConstants.SIM_KA,
          DCMotor.getKrakenX60(2),
          0.0,
          ElevatorConstants.MAX_HEIGHT,
          true, // yerçekimi var
          0.0);

  private final TalonFXSimState leaderSim = leader.getSimState();
  private final TalonFXSimState followerSim = follower.getSimState();

  public ElevatorSim() {
    // Motor yönü ayarlardan ters çevrilirse simülasyon da ona uysun: pozitif voltaj hep yukarı
    boolean leaderClockwise =
        ElevatorConstants.leaderConfig().MotorOutput.Inverted
            == InvertedValue.Clockwise_Positive;
    boolean opposed = ElevatorConstants.FOLLOWER_ALIGNMENT == MotorAlignmentValue.Opposed;
    leaderSim.Orientation = orientation(leaderClockwise);
    followerSim.Orientation = orientation(leaderClockwise != opposed);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    updatePhysics();
    super.updateInputs(inputs);
  }

  /** Motorun verdiği voltajla fiziği bir döngü ilerletir, sonucu sanal motorlara geri yazar. */
  private void updatePhysics() {
    double batteryVolts = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(batteryVolts);
    followerSim.setSupplyVoltage(batteryVolts);

    physics.setInputVoltage(leaderSim.getMotorVoltage());
    physics.update(LOOP_SECONDS);

    double rotorPosition = physics.getPositionMeters() * ROTOR_ROTATIONS_PER_METER;
    double rotorVelocity = physics.getVelocityMetersPerSecond() * ROTOR_ROTATIONS_PER_METER;
    leaderSim.setRawRotorPosition(rotorPosition);
    leaderSim.setRotorVelocity(rotorVelocity);
    followerSim.setRawRotorPosition(rotorPosition);
    followerSim.setRotorVelocity(rotorVelocity);
  }

  private static ChassisReference orientation(boolean clockwisePositive) {
    return clockwisePositive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }
}
