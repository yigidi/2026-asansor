package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.Test;

/** Sanal motorlar gerçek zamanda çalıştığı için bu test birkaç saniye sürer. */
class ElevatorSimTest {
  private static final double MOVE_SECONDS = 2.5;

  private final ElevatorIO.ElevatorIOInputs inputs = new ElevatorIO.ElevatorIOInputs();
  private double highestMeters = 0.0;

  @Test
  void goesUpAndComesBackDown() throws InterruptedException {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    ElevatorIO elevator = new ElevatorSim();

    elevator.setPosition(ElevatorConstants.HIGH_HEIGHT);
    run(elevator);
    assertEquals(
        ElevatorConstants.HIGH_HEIGHT, inputs.positionMeters, ElevatorConstants.TOLERANCE);
    assertEquals(inputs.leaderAppliedVolts, inputs.followerAppliedVolts, 0.05);
    assertTrue(inputs.leaderConnected && inputs.followerConnected);

    elevator.setPosition(0.0);
    run(elevator);
    assertEquals(0.0, inputs.positionMeters, ElevatorConstants.TOLERANCE);

    // Hedefi belirgin şekilde aşmamalı
    assertTrue(
        highestMeters <= ElevatorConstants.HIGH_HEIGHT + ElevatorConstants.TOLERANCE,
        "En yüksek konum: " + highestMeters);
  }

  private void run(ElevatorIO elevator) throws InterruptedException {
    for (double t = 0.0; t < MOVE_SECONDS; t += 0.02) {
      Unmanaged.feedEnable(100);
      Thread.sleep(20);
      elevator.updateInputs(inputs);
      highestMeters = Math.max(highestMeters, inputs.positionMeters);
    }
  }
}
