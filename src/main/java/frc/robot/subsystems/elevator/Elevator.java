// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/** Asansör alt sistemi. Motorları doğrudan tanımaz, yalnızca ElevatorIO ile konuşur. */
public class Elevator extends SubsystemBase {
  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final SysIdRoutine sysId;

  private double goalMeters = 0.0;

  private final Alert leaderDisconnected =
      new Alert("Asansör lider motoruna ulaşılamıyor", AlertType.kError);
  private final Alert followerDisconnected =
      new Alert("Asansör takipçi motoruna ulaşılamıyor", AlertType.kError);
  private final Alert overheating = new Alert("Asansör motoru aşırı ısındı", AlertType.kWarning);

  // AdvantageScope'ta asansörü çizmek için
  private final LoggedMechanism2d mechanism =
      new LoggedMechanism2d(1.0, ElevatorConstants.MAX_HEIGHT + 0.3);
  private final LoggedMechanismLigament2d carriage =
      mechanism
          .getRoot("ElevatorBase", 0.5, 0.1)
          .append(new LoggedMechanismLigament2d("Carriage", 0.0, 90.0));

  public Elevator(ElevatorIO io) {
    this.io = io;
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(ElevatorConstants.SYSID_RAMP).per(Second),
                Volts.of(ElevatorConstants.SYSID_STEP),
                null, // varsayılan süre sınırı: 10 saniye
                state -> Logger.recordOutput("Elevator/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(io::setSysIdVoltage, null, this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    // Disable iken hedef hep bulunduğu yer olur, böylece enable'da eski hedefe fırlamaz
    if (DriverStation.isDisabled()) {
      setGoal(inputs.positionMeters);
    }

    leaderDisconnected.set(!inputs.leaderConnected);
    followerDisconnected.set(!inputs.followerConnected);
    overheating.set(
        Math.max(inputs.leaderTempCelsius, inputs.followerTempCelsius)
            > ElevatorConstants.OVERHEAT_CELSIUS);

    carriage.setLength(inputs.positionMeters);
    Logger.recordOutput("Elevator/Mechanism", mechanism);
    Logger.recordOutput("Elevator/GoalMeters", goalMeters);
    Logger.recordOutput("Elevator/AtGoal", atGoal());
  }

  private void setGoal(double meters) {
    goalMeters = MathUtil.clamp(meters, 0.0, ElevatorConstants.MAX_HEIGHT);
    io.setPosition(goalMeters);
  }

  public boolean atGoal() {
    return MathUtil.isNear(goalMeters, inputs.positionMeters, ElevatorConstants.TOLERANCE);
  }

  /** Verilen yüksekliğe gider, varınca biter. Bittikten sonra motorlar o yüksekliği tutar. */
  public Command goToHeight(double meters) {
    return runOnce(() -> setGoal(meters))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("GoToHeight " + meters);
  }

  /** Motorları bırakır. Asansör yüksekliğini tutmaz, kendi ağırlığıyla yavaşça inebilir. */
  public Command stop() {
    return runOnce(io::neutralMotors).withName("StopElevator");
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }
}
