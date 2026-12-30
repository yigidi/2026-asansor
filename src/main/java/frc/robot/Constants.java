// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Robot genelinde kullanılan sabitler. Alt sistem sabitleri kendi klasörlerinde durur. */
public final class Constants {
  private Constants() {}

  /** Bilgisayarda çalışırken kullanılacak mod. Log tekrar oynatmak için REPLAY yap. */
  public static final Mode SIM_MODE = Mode.SIM;

  /** Kodun şu anki çalışma modu. roboRIO üzerinde her zaman REAL olur. */
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  public enum Mode {
    /** Gerçek robot. */
    REAL,
    /** Fizik simülasyonu. */
    SIM,
    /** Kaydedilmiş bir log dosyasını tekrar oynatma. */
    REPLAY
  }

  public static final class OperatorConstants {
    private OperatorConstants() {}

    public static final int DRIVER_CONTROLLER_PORT = 0;
  }
}
