// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/** Add your docs here. */
public final class ElevatorConstants {
    private ElevatorConstants(){}

    public static final int LEADER_ID = 10;
    public static final int FOLLOWER_ID = 11;
    public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

    public static final double GEARING = 10.0;
    public static final double DRUM_RADIUS = 0.0254;//meters
    public static final double METERS_PER_ROTATION = 2 * Math.PI * DRUM_RADIUS;
    public static final double MAX_HEIGHT = 1.2;//meters
    public static final double STATOR_LIMIT = 60.0;//amps
    
    public static final double KG = 0.11;
    public static final double KV = 1.2;
    public static final double KP = 20.0;
    public static final double KI = 0;
    public static final double KD = 0.5;

    public static final double CRUISE_VELOCITY = 6.0;//motion magic icin drum rps cinsinden
    public static final double ACCELERATION = 12.0;

    //SİM
    public static final double SIM_KV = 7.52;
    public static final double SIM_KA = 0.01;

    public static final double LOW_HEIGHT = 0.3;
    public static final double HIGH_HEIGHT = 1.0;
    public static final double TOLERANCE = 0.02;       // mETERS
    public static final double OVERHEAT_CELSIUS = 80.0;

    //SysId
    public static final double SYSID_RAMP = 0.5;       // V/s
    public static final double SYSID_STEP = 3.0;       // V

    public static TalonFXConfiguration motorConfig() {
    var config = new TalonFXConfiguration();
    config.Feedback.SensorToMechanismRatio = GEARING;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    config.Slot0.kG = KG;
    config.Slot0.kV = KV;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION;
    return config;
  }
    public static TalonFXConfiguration leaderConfig() {
    var config = motorConfig();
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_HEIGHT / METERS_PER_ROTATION;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    return config;
  }
}
