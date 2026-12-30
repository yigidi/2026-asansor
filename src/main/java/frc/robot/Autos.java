package frc.robot;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;

/**
 * BLine ile otonom. Yollar src/main/deploy/autos/paths içinde, ortak hız sınırları
 * autos/config.json içinde durur. Yollar mavi ittifaka göre çizilir, kırmızıda kendiliğinden
 * çevrilir.
 */
public class Autos {
  private final LoggedDashboardChooser<Command> chooser =
      new LoggedDashboardChooser<>("Auto Choices");

  private final FollowPath.Builder pathBuilder;

  public Autos(CommandSwerveDrivetrain drivetrain, Elevator elevator) {
    pathBuilder =
        new FollowPath.Builder(
                drivetrain,
                drivetrain::getPose,
                drivetrain::getRobotRelativeSpeeds,
                drivetrain::driveRobotRelative,
                new PIDController(3.0, 0.0, 0.0), // kalan mesafe
                new PIDController(2.8, 0.0, 0.02), // dönüş
                new PIDController(3.0, 0.0, 0.0)) // çizgiden sapma
            .withDefaultShouldFlip();

    configureLogging();

    // Yol dosyasındaki "lib_key" adları. Yollar yüklenmeden önce kaydedilir.
    FollowPath.registerEventTrigger("ElevatorDown", elevator.goToHeight(0.0));
    FollowPath.registerEventTrigger(
        "ElevatorLow", elevator.goToHeight(ElevatorConstants.LOW_HEIGHT));
    FollowPath.registerEventTrigger(
        "ElevatorHigh", elevator.goToHeight(ElevatorConstants.HIGH_HEIGHT));

    chooser.addDefaultOption("Hareketsiz", Commands.none());
    chooser.addOption("Ornek", startingPath("ornek", drivetrain));
  }

  /** Dashboard'da seçili olan otonom. */
  public Command getSelected() {
    return chooser.get();
  }

  /**
   * Otonomun ilk yolu: robotun yolun başlangıç noktasında durduğunu kabul edip konumu oraya
   * sıfırlar, sonra yolu izler.
   */
  private Command startingPath(String name, CommandSwerveDrivetrain drivetrain) {
    return pathBuilder.withPoseReset(drivetrain::resetPose).build(new Path(name));
  }

  private static void configureLogging() {
    FollowPath.setBooleanLoggingConsumer(
        pair -> Logger.recordOutput("BLine/" + pair.getFirst(), pair.getSecond()));
    FollowPath.setDoubleLoggingConsumer(
        pair -> Logger.recordOutput("BLine/" + pair.getFirst(), pair.getSecond()));
    FollowPath.setPoseLoggingConsumer(
        pair -> Logger.recordOutput("BLine/" + pair.getFirst(), pair.getSecond()));
    FollowPath.setTranslationListLoggingConsumer(
        pair -> Logger.recordOutput("BLine/" + pair.getFirst(), pair.getSecond()));
  }
}
