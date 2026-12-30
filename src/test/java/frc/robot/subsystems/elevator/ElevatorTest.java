package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Elevator'ı motor olmadan, sahte bir IO ile dener. */
class ElevatorTest {
  private static class FakeIO implements ElevatorIO {
    double position = 0.0;
    double requested = Double.NaN;

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
      inputs.positionMeters = position;
    }

    @Override
    public void setPosition(double meters) {
      requested = meters;
    }

    @Override
    public void setSysIdVoltage(Voltage volts) {}

    @Override
    public void neutralMotors() {
      requested = Double.NaN;
    }
  }

  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private FakeIO io;
  private Elevator elevator;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    setEnabled(true);
    io = new FakeIO();
    elevator = new Elevator(io);
  }

  @AfterEach
  void tearDown() {
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
  }

  @Test
  void goalIsClampedToTravel() {
    scheduler.schedule(elevator.goToHeight(5.0));
    scheduler.run();
    assertEquals(ElevatorConstants.MAX_HEIGHT, io.requested);

    scheduler.schedule(elevator.goToHeight(-1.0));
    scheduler.run();
    assertEquals(0.0, io.requested);
  }

  @Test
  void commandEndsOnlyWithinTolerance() {
    Command command = elevator.goToHeight(ElevatorConstants.HIGH_HEIGHT);
    scheduler.schedule(command);
    scheduler.run();

    io.position = ElevatorConstants.HIGH_HEIGHT - 2 * ElevatorConstants.TOLERANCE;
    scheduler.run();
    assertFalse(elevator.atGoal());
    assertTrue(command.isScheduled());

    io.position = ElevatorConstants.HIGH_HEIGHT - ElevatorConstants.TOLERANCE / 2;
    scheduler.run();
    assertTrue(elevator.atGoal());
    assertFalse(command.isScheduled());
  }

  @Test
  void disablingResetsGoalToCurrentPosition() {
    scheduler.schedule(elevator.goToHeight(ElevatorConstants.HIGH_HEIGHT));
    scheduler.run();
    assertEquals(ElevatorConstants.HIGH_HEIGHT, io.requested);

    io.position = 0.4;
    setEnabled(false);
    scheduler.run();
    setEnabled(true);
    scheduler.run();
    assertEquals(0.4, io.requested);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
}
