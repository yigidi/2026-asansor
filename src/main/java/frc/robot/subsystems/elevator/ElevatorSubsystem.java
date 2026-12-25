// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import java.util.logging.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

public class ElevatorSubsystem extends SubsystemBase {
  /** Creates a new ElevatorSubsystem. */
  private final ElevatorSubsystemIO io;
  private final ElevatorSubysytemIOInputsAutoLogged inputs = new ElevatorSubysytemIOInputsAutoLogged();
  public ElevatorSubsystem() {
    if(Robot.isReal()){
      io = new RealElevatorSubsystem();
    }else{
      io = new NoElevatorSubsystem();
    }
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
  }

  public void setElevatorVoltage(double voltage){
    io.setElevatorVoltage(voltage);
  }

  public void stopElevator(){
    io.stopElevator();
  }
}
