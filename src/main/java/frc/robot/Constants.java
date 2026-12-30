// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Robot genelinde kullanılan sabitler. Alt sistem sabitleri kendi klasörlerinde durur. */
public final class Constants {
  private Constants() {}

  /** Kodun şu anki çalışma modu: roboRIO üzerinde REAL, bilgisayarda SIM. */
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : Mode.SIM;

  public enum Mode {
    /** Gerçek robot. */
    REAL,
    /** Fizik simülasyonu. */
    SIM
  }

  public static final class OperatorConstants {
    private OperatorConstants() {}

    public static final int DRIVER_CONTROLLER_PORT = 0;
  }
}
