// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.OperatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.ElevatorSim;
import frc.robot.subsystems.elevator.RealElevator;

/** Alt sistemlerin oluşturulduğu ve tuşların komutlara bağlandığı yer. */
public class RobotContainer {
  private static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private static final double MAX_ANGULAR_RATE = 2 * Math.PI; // rad/s, saniyede 1 tur
  private static final double DEADBAND = 0.1;

  private final CommandXboxController driverController =
      new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);

  private final Elevator elevator =
      new Elevator(
          switch (Constants.CURRENT_MODE) {
            case REAL -> new RealElevator();
            case SIM -> new ElevatorSim();
          });

  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  private final Autos autos = new Autos(drivetrain, elevator);

  private final SwerveRequest.FieldCentric fieldCentric =
      new SwerveRequest.FieldCentric()
          .withDeadband(MAX_SPEED * DEADBAND)
          .withRotationalDeadband(MAX_ANGULAR_RATE * DEADBAND)
          .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric()
          .withDeadband(MAX_SPEED * DEADBAND)
          .withRotationalDeadband(MAX_ANGULAR_RATE * DEADBAND)
          .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    configureDriveBindings();
    configureElevatorBindings();
  }

  private void configureDriveBindings() {
    // WPILib'de ileri = +X, sol = +Y, saat yönünün tersi = +; çubuk eksenleri bunun tersidir
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(
            () ->
                fieldCentric
                    .withVelocityX(-driverController.getLeftY() * MAX_SPEED)
                    .withVelocityY(-driverController.getLeftX() * MAX_SPEED)
                    .withRotationalRate(-driverController.getRightX() * MAX_ANGULAR_RATE)));

    driverController
        .leftBumper()
        .whileTrue(
            drivetrain.applyRequest(
                () ->
                    robotCentric
                        .withVelocityX(-driverController.getLeftY() * MAX_SPEED)
                        .withVelocityY(-driverController.getLeftX() * MAX_SPEED)
                        .withRotationalRate(-driverController.getRightX() * MAX_ANGULAR_RATE)));
    driverController.rightBumper().whileTrue(drivetrain.applyRequest(() -> brake));

    // Robotun o an baktığı yönü "ileri" kabul et
    driverController.start().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

    // Disable iken son sürüş isteği motorlarda kalmasın
    RobotModeTriggers.disabled()
        .whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true));
  }

  private void configureElevatorBindings() {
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
    return autos.getSelected();
  }
}
