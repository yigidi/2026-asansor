// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.ElevatorSim;
import frc.robot.subsystems.elevator.RealElevator;

/** Alt sistemlerin oluşturulduğu ve tuşların komutlara bağlandığı yer. */
public class RobotContainer {
  private final CommandXboxController driverController =
      new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);

  private final Elevator elevator =
      new Elevator(
          switch (Constants.CURRENT_MODE) {
            case REAL -> new RealElevator();
            case SIM -> new ElevatorSim();
          });

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    driverController.a().onTrue(elevator.goToHeight(0.0));
    driverController.x().onTrue(elevator.goToHeight(ElevatorConstants.LOW_HEIGHT));
    driverController.y().onTrue(elevator.goToHeight(ElevatorConstants.HIGH_HEIGHT));

    // SysId yalnızca test modunda, tuş basılı tutulduğu sürece çalışır
    Trigger testMode = RobotModeTriggers.test();
    testMode.and(driverController.povUp())
        .whileTrue(elevator.sysIdQuasistatic(Direction.kForward));
    testMode.and(driverController.povDown())
        .whileTrue(elevator.sysIdQuasistatic(Direction.kReverse));
    testMode.and(driverController.povRight())
        .whileTrue(elevator.sysIdDynamic(Direction.kForward));
    testMode.and(driverController.povLeft())
        .whileTrue(elevator.sysIdDynamic(Direction.kReverse));
  }

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
