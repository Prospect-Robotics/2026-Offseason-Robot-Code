package com.team2813.util.motor;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.networktables.NetworkTable;

public class MotorLogging {
  private TalonFX motor;
  private NetworkTable networkTable;

  public MotorLogging(TalonFX motor, NetworkTable networkTable) {
    this.networkTable = networkTable;
    this.motor = motor;
  }
}
